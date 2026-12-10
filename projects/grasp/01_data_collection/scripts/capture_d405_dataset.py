"""
capture_d405_dataset.py — D405 视觉抓取数据集科学采集工具（带 Session 分组 + 帧差防重 + 对齐深度保存）

为什么不能用普通录屏连拍建数据集？
    1. 连拍 100 帧画面高度雷同，随机划分后 Train 和 Val 存在严重数据泄露；
    2. 两段式 Look-Again 抓取同时需要高空视角 (`high`, ~35cm) 和近距视角 (`low`, ~14cm)；
    3. 同步存下 `metadata.csv`（含 session_id / height_tag / is_background / lighting），
       后续 `prepare_and_split_dataset.py` 就能全自动做「按 Session 分组分层划分 + 数据均衡体检」。

用法（运行前先关闭 RealSense.Viewer.exe 和 launch_studio.py，需在 msdk 环境运行）：
    python projects/grasp/01_data_collection/scripts/capture_d405_dataset.py --dataset 20261210_grasp_v1 --session S01_daylight --height high
    python projects/grasp/01_data_collection/scripts/capture_d405_dataset.py --dataset 20261210_grasp_v1 --session S02_lamp --height low

交互快捷键：
    [Space] 采集 1 帧（若与上一帧画面几乎没变，会提示防重拦截；按 [f] 可强制保存）
    [h]     切换当前高度标签 high <-> low（方便原地拍完高空再拍近距）
    [b]     切换是否标记为「纯背景负样本」is_background=True/False
    [d]     删除刚拍的最后 1 张（拍糊了随时撤销）
    [q/Esc] 安全退出并打印本批次采集统计
"""

from __future__ import annotations

import argparse
import csv
import time
from pathlib import Path
from typing import Dict, List, Optional

import cv2
import numpy as np
import yaml

import sys

ROOT_DIR = Path(__file__).resolve().parents[4]
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

ROOT_RAW_DIR = ROOT_DIR / "projects" / "grasp" / "01_data_collection" / "raw"
SPEC_PATH = ROOT_DIR / "projects" / "grasp" / "01_data_collection" / "configs" / "grasp_dataset_spec.yaml"


def load_spec(path: Path = SPEC_PATH) -> Dict:
    if path.exists():
        return yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    return {}


def compute_frame_mad(prev_rgb: Optional[np.ndarray], curr_rgb: np.ndarray) -> float:
    """计算两帧缩小灰度图的平均绝对差 (MAD)，防止手抖连拍几乎相同的重复帧。"""
    if prev_rgb is None:
        return 999.0
    g1 = cv2.resize(cv2.cvtColor(prev_rgb, cv2.COLOR_RGB2GRAY), (160, 120))
    g2 = cv2.resize(cv2.cvtColor(curr_rgb, cv2.COLOR_RGB2GRAY), (160, 120))
    return float(np.mean(np.abs(g1.astype(np.float32) - g2.astype(np.float32))))


def append_metadata_row(csv_path: Path, row: Dict[str, str]) -> None:
    fields = ["filename", "session_id", "height_tag", "lighting", "is_background", "center_depth_mm", "timestamp"]
    exists = csv_path.exists()
    with csv_path.open("a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        if not exists:
            writer.writeheader()
        writer.writerow(row)


def remove_last_metadata_row(csv_path: Path) -> Optional[str]:
    if not csv_path.exists():
        return None
    lines = csv_path.read_text(encoding="utf-8").splitlines()
    if len(lines) <= 1:
        return None
    last_filename = lines[-1].split(",")[0]
    csv_path.write_text("\n".join(lines[:-1]) + "\n", encoding="utf-8")
    return last_filename


def run_capture(args: argparse.Namespace) -> None:
    import pyrealsense2 as rs

    spec = load_spec()
    cam_cfg = spec.get("camera", {})
    width = int(cam_cfg.get("width", 640))
    height = int(cam_cfg.get("height", 480))
    fps = int(cam_cfg.get("fps", 30))
    save_depth = bool(cam_cfg.get("save_aligned_depth_npy", True))
    min_mad = float(cam_cfg.get("min_frame_diff_mad", 6.0))

    dataset_dir = ROOT_RAW_DIR / args.dataset
    img_dir = dataset_dir / "images"
    depth_dir = dataset_dir / "depth_npy"
    label_dir = dataset_dir / "labels"
    meta_csv = dataset_dir / "metadata.csv"

    for d in (img_dir, label_dir):
        d.mkdir(parents=True, exist_ok=True)
    if save_depth:
        depth_dir.mkdir(parents=True, exist_ok=True)

    # 写入 classes.txt 供 X-AnyLabeling 直接导入，保证类别顺序绝对一致
    classes = spec.get("classes", {0: "block", 1: "pen", 2: "cap"})
    ordered_names = [str(classes[k]) for k in sorted(classes.keys())]
    (dataset_dir / "classes.txt").write_text("\n".join(ordered_names) + "\n", encoding="utf-8")

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, width, height, rs.format.rgb8, fps)
    config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)

    print(f"正在连接 RealSense D405 -> 数据保存至: {dataset_dir}")
    profile = pipeline.start(config)
    align = rs.align(rs.stream.color)
    depth_scale = float(profile.get_device().first_depth_sensor().get_depth_scale())
    rs_intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()

    # 记录本数据集使用的 D405 出厂内参
    intr_yaml = dataset_dir / "camera_intrinsics.yaml"
    if not intr_yaml.exists():
        intr_dict = {
            "width": int(rs_intr.width),
            "height": int(rs_intr.height),
            "fx": float(rs_intr.fx),
            "fy": float(rs_intr.fy),
            "cx": float(rs_intr.ppx),
            "cy": float(rs_intr.ppy),
            "coeffs": [float(c) for c in rs_intr.coeffs],
            "depth_scale": depth_scale,
        }
        intr_yaml.write_text(yaml.safe_dump(intr_dict, sort_keys=False), encoding="utf-8")

    height_tag = args.height
    is_bg = bool(args.background)
    last_saved_rgb: Optional[np.ndarray] = None
    saved_files: List[str] = []
    existing_count = len(list(img_dir.glob("*.png")))
    session_saved = 0

    win = "Stage 1: D405 Dataset Collector (SPACE=Save | h=High/Low | b=BG | d=Undo | q=Quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    print(
        f"✓ 采集就绪 | Session={args.session} | 类别={ordered_names} | 已有图片={existing_count} 张\n"
        "  每拍 1 张请挪动/旋转物体或微调手腕位置，保证视角与尺度多样性！"
    )

    try:
        while True:
            frames = pipeline.wait_for_frames(timeout_ms=3000)
            aligned = align.process(frames)
            c_frame = aligned.get_color_frame()
            d_frame = aligned.get_depth_frame()
            if not c_frame or not d_frame:
                continue

            rgb = np.asanyarray(c_frame.get_data())
            depth_m = np.asanyarray(d_frame.get_data()).astype(np.float32) * depth_scale
            cx_d = depth_m[height // 2 - 4 : height // 2 + 5, width // 2 - 4 : width // 2 + 5]
            valid_d = cx_d[(cx_d > 0.05) & (cx_d < 2.0)]
            center_mm = float(np.median(valid_d) * 1000.0) if valid_d.size > 0 else 0.0
            mad = compute_frame_mad(last_saved_rgb, rgb)

            vis = rgb.copy()
            # 绘制取景参考框与状态 HUD
            cv2.rectangle(vis, (0, 0), (width, 54), (18, 22, 28), -1)
            tag_color = (80, 255, 160) if height_tag == "high" else (80, 210, 255)
            bg_str = " [BG-NEG]" if is_bg else ""
            hud1 = f"Session:{args.session} | Height:{height_tag.upper()}{bg_str} | Saved:{session_saved} (Total:{existing_count + session_saved})"
            hud2 = f"CenterDepth:{center_mm:.0f}mm | DiffMAD:{mad:.1f} ({'READY' if mad >= min_mad else 'MOVE OBJECT!'})"
            cv2.putText(vis, hud1, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.50, tag_color, 1, cv2.LINE_AA)
            cv2.putText(vis, hud2, (8, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (235, 240, 245), 1, cv2.LINE_AA)
            cv2.drawMarker(vis, (width // 2, height // 2), (255, 220, 0), cv2.MARKER_CROSS, 18, 1)

            cv2.imshow(win, cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), 27):
                break
            elif key == ord("h"):
                height_tag = "low" if height_tag == "high" else "high"
                print(f"  切换高度标签 -> {height_tag}")
            elif key == ord("b"):
                is_bg = not is_bg
                print(f"  切换纯背景负样本标记 -> {is_bg}")
            elif key in (ord(" "), ord("f")):
                force = key == ord("f")
                if not force and mad < min_mad:
                    print(f"  ! 防重拦截：当前画面与上一张几乎无变化 (MAD={mad:.1f} < {min_mad})，请挪动物体后再拍（或按 f 强拍）")
                    continue
                ts = time.strftime("%Y%m%d_%H%M%S")
                idx = existing_count + session_saved + 1
                stem = f"{args.session}_{height_tag}_{idx:04d}_{ts}"
                fname = f"{stem}.png"
                ok_enc, buf = cv2.imencode(".png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                if not ok_enc:
                    print("  ! PNG 编码失败，已跳过")
                    continue
                (img_dir / fname).write_bytes(buf.tobytes())
                if save_depth:
                    np.save(str(depth_dir / f"{stem}.npy"), depth_m.astype(np.float16))
                append_metadata_row(
                    meta_csv,
                    {
                        "filename": fname,
                        "session_id": args.session,
                        "height_tag": height_tag,
                        "lighting": args.lighting,
                        "is_background": "1" if is_bg else "0",
                        "center_depth_mm": f"{center_mm:.1f}",
                        "timestamp": ts,
                    },
                )
                last_saved_rgb = rgb.copy()
                saved_files.append(stem)
                session_saved += 1
                print(f"  ✓ [{session_saved}] 已保存 {fname} (depth={center_mm:.0f}mm, bg={is_bg})")
            elif key == ord("d"):
                if saved_files:
                    stem = saved_files.pop()
                    (img_dir / f"{stem}.png").unlink(missing_ok=True)
                    (depth_dir / f"{stem}.npy").unlink(missing_ok=True)
                    remove_last_metadata_row(meta_csv)
                    session_saved = max(0, session_saved - 1)
                    print(f"  已撤销并删除: {stem}.png")
    finally:
        pipeline.stop()
        cv2.destroyAllWindows()
        print(f"\n采集结束：本 Session ({args.session}) 共新增 {session_saved} 张图片 -> {img_dir}")


def main() -> None:
    from shared.env_guard import require_env

    require_env("msdk", task_name="D405 数据集采集")
    parser = argparse.ArgumentParser(description="Stage 1: D405 科学数据集采集器（Session 分组 + 防重）")
    parser.add_argument("--dataset", type=str, default="20261210_grasp_v1", help="数据集版本目录名")
    parser.add_argument("--session", type=str, required=True, help="独立采集批次名（如 S01_daylight, S02_lamp）")
    parser.add_argument("--height", choices=("high", "low"), default="high", help="初始高度标签 (high~35cm / low~14cm)")
    parser.add_argument("--lighting", type=str, default="normal", help="光照记录标签（如 daylight / lamp / dim）")
    parser.add_argument("--background", action="store_true", help="是否默认标记为纯背景负样本")
    args = parser.parse_args()
    run_capture(args)


if __name__ == "__main__":
    main()
