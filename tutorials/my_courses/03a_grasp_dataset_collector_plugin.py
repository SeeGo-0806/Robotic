"""
03a_grasp_dataset_collector_plugin.py — 目标抓取 Stage 1：上位机联动 D405 数据集采图插件
• 零串口/相机冲突：直接用右侧 6 轴微调把臂摆到高空 (~35cm) 或近距 (~14cm)，点上方「📷 插件采样」拍图！
• 自动高度打标：按 D405 中心深度自动判定 high (>=230mm) 或 low (<230mm)，自带帧差防重拦截。
• 拍糊随时点「↩ 撤销」自动删除刚保存的 PNG / 深度 / metadata 记录。
• 换批次 (S01->S02) 或拍空桌负样本：改 grasp_dataset_spec.yaml 的 active_capture 后点「🔄 热重载」即生效！
"""

from __future__ import annotations

import csv
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml

SPEC_PATH = Path(r"C:\Robotic\projects\grasp\01_data_collection\configs\grasp_dataset_spec.yaml")
RAW_ROOT = Path(r"C:\Robotic\projects\grasp\01_data_collection\raw")


def _compute_mad(prev_rgb: Optional[np.ndarray], curr_rgb: np.ndarray) -> float:
    if prev_rgb is None:
        return 999.0
    g1 = cv2.resize(cv2.cvtColor(prev_rgb, cv2.COLOR_RGB2GRAY), (160, 120))
    g2 = cv2.resize(cv2.cvtColor(curr_rgb, cv2.COLOR_RGB2GRAY), (160, 120))
    return float(np.mean(np.abs(g1.astype(np.float32) - g2.astype(np.float32))))


def _read_metadata_stats(csv_path: Path, session_id: str) -> Dict[str, int]:
    stats = {"total": 0, "session": 0, "high": 0, "low": 0, "bg": 0}
    if not csv_path.exists():
        return stats
    try:
        with csv_path.open("r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                stats["total"] += 1
                if row.get("session_id") == session_id:
                    stats["session"] += 1
                ht = row.get("height_tag", "")
                if ht == "high":
                    stats["high"] += 1
                elif ht == "low":
                    stats["low"] += 1
                if row.get("is_background") == "1":
                    stats["bg"] += 1
    except Exception:
        pass
    return stats


class GraspDatasetCollectorPlugin:
    """
    Studio V4 外部视觉插件（Stage 1 采图）：
    严格复用 projects/grasp/01_data_collection/configs/grasp_dataset_spec.yaml 与 raw/<dataset>/ 规范。
    """

    name = "03a_grasp_dataset_collector"

    def __init__(self, spec_path: Path = SPEC_PATH, raw_root: Path = RAW_ROOT) -> None:
        self.spec_path = Path(spec_path)
        self.raw_root = Path(raw_root)
        self._load_spec()

        self.dataset_dir = self.raw_root / self.dataset_name
        self.img_dir = self.dataset_dir / "images"
        self.depth_dir = self.dataset_dir / "depth_npy"
        self.label_dir = self.dataset_dir / "labels"
        self.meta_csv = self.dataset_dir / "metadata.csv"

        # 保留 samples 列表供 Studio 识别「支持采样 + 撤销」按钮
        self.samples: List[str] = []
        self._last_saved_rgb: Optional[np.ndarray] = None
        self._latest_rgb: Optional[np.ndarray] = None
        self._latest_depth_m: Optional[np.ndarray] = None
        self._latest_intr: Dict[str, Any] = {}
        self._latest_center_mm: float = 0.0
        self._latest_height_tag: str = "high"
        self._latest_mad: float = 999.0
        self._stats = _read_metadata_stats(self.meta_csv, self.session_id)

    def _load_spec(self) -> None:
        cfg = yaml.safe_load(self.spec_path.read_text(encoding="utf-8")) if self.spec_path.exists() else {}
        cfg = cfg or {}
        self.dataset_name = str(cfg.get("dataset_name", "20261210_grasp_v1"))
        classes = cfg.get("classes", {0: "block", 1: "pen", 2: "cap"})
        self.class_names = [str(classes[k]) for k in sorted(classes.keys())]

        cam = cfg.get("camera", {}) or {}
        self.save_depth = bool(cam.get("save_aligned_depth_npy", True))
        self.min_mad = float(cam.get("min_frame_diff_mad", 6.0))

        targets = cfg.get("capture_targets", {}) or {}
        self.target_total = int(targets.get("recommended_total_images", 280))

        ac = cfg.get("active_capture", {}) or {}
        self.session_id = str(ac.get("session_id", "S01_daylight"))
        self.lighting = str(ac.get("lighting", "daylight"))
        self.is_background = bool(ac.get("is_background", False))
        self.height_thresh_mm = float(ac.get("auto_height_threshold_mm", 230.0))

    def _ensure_dirs_and_meta(self, intr: Dict[str, Any]) -> None:
        self.img_dir.mkdir(parents=True, exist_ok=True)
        self.label_dir.mkdir(parents=True, exist_ok=True)
        if self.save_depth:
            self.depth_dir.mkdir(parents=True, exist_ok=True)
        (self.dataset_dir / "classes.txt").write_text("\n".join(self.class_names) + "\n", encoding="utf-8")

        intr_yaml = self.dataset_dir / "camera_intrinsics.yaml"
        if not intr_yaml.exists() and intr:
            clean_intr = {
                "width": int(intr.get("width", 640)),
                "height": int(intr.get("height", 480)),
                "fx": float(intr.get("fx", 0.0)),
                "fy": float(intr.get("fy", 0.0)),
                "cx": float(intr.get("cx", 0.0)),
                "cy": float(intr.get("cy", 0.0)),
                "coeffs": [float(c) for c in intr.get("coeffs", [0.0] * 5)],
            }
            intr_yaml.write_text(yaml.safe_dump(clean_intr, sort_keys=False), encoding="utf-8")

    def process_frame(
        self,
        rgb: np.ndarray,
        depth_m: Optional[np.ndarray],
        intr: Dict[str, Any],
        robot_state: Optional[Dict[str, Any]] = None,
    ) -> Tuple[np.ndarray, str, Dict[str, Any]]:
        vis = rgb.copy()
        h, w = vis.shape[:2]

        # 计算中心区域中位深度，自动判断 high (>=230mm) / low (<230mm)
        center_mm = 0.0
        if depth_m is not None and depth_m.size > 0:
            dh, dw = depth_m.shape[:2]
            patch = depth_m[max(0, dh // 2 - 6) : min(dh, dh // 2 + 7), max(0, dw // 2 - 6) : min(dw, dw // 2 + 7)]
            valid = patch[np.isfinite(patch) & (patch >= 0.05) & (patch <= 2.0)]
            if valid.size > 0:
                center_mm = float(np.median(valid) * 1000.0)

        height_tag = "high" if (center_mm <= 0.0 or center_mm >= self.height_thresh_mm) else "low"
        mad = _compute_mad(self._last_saved_rgb, rgb)
        ready = mad >= self.min_mad

        # 缓存最新帧供点击「📷 插件采样」时保存
        self._latest_rgb = rgb.copy()
        self._latest_depth_m = depth_m.copy() if depth_m is not None else None
        self._latest_intr = dict(intr) if intr else {}
        self._latest_center_mm = center_mm
        self._latest_height_tag = height_tag
        self._latest_mad = mad

        # 绘制专业采图 HUD 叠加层
        cv2.rectangle(vis, (0, 0), (w, 56), (16, 20, 26), -1)
        h_color = (70, 245, 150) if height_tag == "high" else (70, 210, 255)
        bg_tag = " [BG-NEG]" if self.is_background else ""
        line1 = (
            f"Dataset:{self.dataset_name} | Session:{self.session_id} | "
            f"AutoHeight:{height_tag.upper()} ({center_mm:.0f}mm){bg_tag}"
        )
        mad_color = (80, 255, 140) if ready else (255, 170, 60)
        line2 = (
            f"Total:{self._stats['total']}/{self.target_total} "
            f"(Sess:{self._stats['session']} | H:{self._stats['high']} L:{self._stats['low']} BG:{self._stats['bg']}) | "
            f"{'READY' if ready else 'MOVE OBJECT!'} (MAD={mad:.1f})"
        )
        cv2.putText(vis, line1[:95], (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.48, h_color, 1, cv2.LINE_AA)
        cv2.putText(vis, line2[:95], (8, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.48, mad_color, 1, cv2.LINE_AA)

        # 绘制中央安全取景十字与 70% 工作参考框
        cv2.drawMarker(vis, (w // 2, h // 2), (255, 220, 0), cv2.MARKER_CROSS, 18, 1)
        cv2.rectangle(vis, (int(w * 0.15), int(h * 0.15)), (int(w * 0.85), int(h * 0.85)), (60, 90, 110), 1)

        status = (
            f"[{self.session_id}] 自动高度={height_tag.upper()} ({center_mm:.0f}mm) | "
            f"总计 {self._stats['total']}/{self.target_total} 张 (高:{self._stats['high']} 低:{self._stats['low']} 负:{self._stats['bg']}) | "
            f"{'可点击「📷 插件采样」拍图' if ready else '画面与上一张过于相似，请先挪动/旋转物体！'}"
        )
        metrics = {
            "session": self.session_id,
            "height": height_tag,
            "depth_mm": round(center_mm, 1),
            "mad": round(mad, 1),
            "total": self._stats["total"],
            "session_cnt": self._stats["session"],
            "high": self._stats["high"],
            "low": self._stats["low"],
            "bg": self._stats["bg"],
        }
        return vis, status, metrics

    def capture_sample(self, T_base_link6: np.ndarray, joints_deg: Sequence[float]) -> Tuple[bool, str]:
        if self._latest_rgb is None:
            return False, "尚未收到 D405 图像帧，请确认相机已开启"

        if self._latest_mad < self.min_mad:
            return (
                False,
                f"防重拦截：画面与上一张几乎一致 (MAD={self._latest_mad:.1f} < {self.min_mad})，请先挪动/旋转物体再点采样！",
            )

        self._ensure_dirs_and_meta(self._latest_intr)
        ts = time.strftime("%Y%m%d_%H%M%S")
        idx = self._stats["total"] + 1
        stem = f"{self.session_id}_{self._latest_height_tag}_{idx:04d}_{ts}"
        fname = f"{stem}.png"

        # 使用 imencode + write_bytes，100% 免疫中文路径问题
        ok_enc, buf = cv2.imencode(".png", cv2.cvtColor(self._latest_rgb, cv2.COLOR_RGB2BGR))
        if not ok_enc:
            return False, "PNG 图像编码失败"
        (self.img_dir / fname).write_bytes(buf.tobytes())

        if self.save_depth and self._latest_depth_m is not None:
            np.save(str(self.depth_dir / f"{stem}.npy"), self._latest_depth_m.astype(np.float16))

        fields = [
            "filename",
            "session_id",
            "height_tag",
            "lighting",
            "is_background",
            "center_depth_mm",
            "timestamp",
            "joints_deg",
        ]
        exists = self.meta_csv.exists()
        with self.meta_csv.open("a", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            if not exists:
                writer.writeheader()
            writer.writerow(
                {
                    "filename": fname,
                    "session_id": self.session_id,
                    "height_tag": self._latest_height_tag,
                    "lighting": self.lighting,
                    "is_background": "1" if self.is_background else "0",
                    "center_depth_mm": f"{self._latest_center_mm:.1f}",
                    "timestamp": ts,
                    "joints_deg": " ".join(f"{float(j):.1f}" for j in list(joints_deg)[:6]),
                }
            )

        self._last_saved_rgb = self._latest_rgb.copy()
        self.samples.append(stem)
        self._stats = _read_metadata_stats(self.meta_csv, self.session_id)
        return (
            True,
            f"✓ 已保存第 {self._stats['total']} 张: {fname} ({self._latest_height_tag}, {self._latest_center_mm:.0f}mm)",
        )

    def undo_sample(self) -> Tuple[bool, str]:
        if not self.samples:
            return False, "本次会话暂无可撤销的新拍图片"
        stem = self.samples.pop()
        (self.img_dir / f"{stem}.png").unlink(missing_ok=True)
        (self.depth_dir / f"{stem}.npy").unlink(missing_ok=True)

        if self.meta_csv.exists():
            lines = self.meta_csv.read_text(encoding="utf-8").splitlines()
            if len(lines) > 1 and lines[-1].startswith(f"{stem}.png,"):
                self.meta_csv.write_text("\n".join(lines[:-1]) + "\n", encoding="utf-8")

        self._last_saved_rgb = None
        self._stats = _read_metadata_stats(self.meta_csv, self.session_id)
        return True, f"↩ 已撤销并删除: {stem}.png（当前总计 {self._stats['total']} 张）"


def create_plugin() -> GraspDatasetCollectorPlugin:
    return GraspDatasetCollectorPlugin()
