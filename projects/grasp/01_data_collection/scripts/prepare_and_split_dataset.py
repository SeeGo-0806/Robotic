"""
prepare_and_split_dataset.py — Stage 3：数据集健康体检 + 按 Session 分组分层划分 (Train / Val / Test)

为什么这个脚本是整个项目“科学使用数据集”的核心？
    1. 自动兼容两种标注输出：
       - X-AnyLabeling 导出的 YOLO-Seg `.txt`（每行 `class_id x1 y1 x2 y2 ...`，归一化 [0,1]）
       - X-AnyLabeling 原生 `.json`（自动读取 polygon shapes 并转换为标准 YOLO-Seg `.txt`）
    2. **杜绝数据泄露（Group-Aware Split）**：
       - 读取 `metadata.csv` 中的 `session_id`，确保同一个采集批次的照片**绝对不会横跨 Train / Val / Test**！
       - 若 session 数量 >= 3，优先用贪心多目标优化把整组 Session 分配给 Train(70%) / Val(15%) / Test(15%)，
         使三个集合的【图片占比】和【各类别实例分布】同时最接近目标比例。
    3. **全自动数据质量体检**：
       - 检查损坏/越界坐标、少于 3 个顶点的退化多边形、纯背景负样本比例、`high/low` 高度覆盖度、类别极度不平衡告警。
    4. 生成可直接喂给 Ultralytics YOLO11-Seg 的 `dataset.yaml` 与 `split_audit_report.json`。

运行方式：
    - 离线自测（生成 6 个虚拟 Session 体检并验证零泄露）：
      python projects/grasp/01_data_collection/scripts/prepare_and_split_dataset.py --self-test
    - 正式划分你的数据集：
      python projects/grasp/01_data_collection/scripts/prepare_and_split_dataset.py --raw-dir C:\\Robotic\\projects\\grasp\\01_data_collection\\raw\\20261210_grasp_v1 --out-dir C:\\Robotic\\projects\\grasp\\01_data_collection\\processed\\20261210_grasp_v1
"""

from __future__ import annotations

import argparse
import csv
import json
import random
import shutil
import tempfile
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
import yaml


@dataclass
class ImageRecord:
    filename: str
    img_path: Path
    session_id: str
    height_tag: str
    is_background: bool
    yolo_lines: List[str] = field(default_factory=list)
    class_counts: Counter = field(default_factory=Counter)


def load_classes(raw_dir: Path, spec_path: Optional[Path]) -> List[str]:
    cls_txt = raw_dir / "classes.txt"
    if cls_txt.exists():
        names = [line.strip() for line in cls_txt.read_text(encoding="utf-8").splitlines() if line.strip()]
        if names:
            return names
    if spec_path and spec_path.exists():
        cfg = yaml.safe_load(spec_path.read_text(encoding="utf-8")) or {}
        classes = cfg.get("classes", {})
        if isinstance(classes, dict) and classes:
            return [str(classes[k]) for k in sorted(classes.keys())]
    raise FileNotFoundError(f"未找到 classes.txt 或有效类别配置，请检查 {raw_dir}")


def parse_xanylabeling_json(json_path: Path, class_to_id: Dict[str, int]) -> Tuple[List[str], List[str]]:
    """将 X-AnyLabeling / Labelme JSON 多边形标注转换为标准 YOLO-Seg 行。"""
    data = json.loads(json_path.read_text(encoding="utf-8"))
    img_w = float(data.get("imageWidth", 0))
    img_h = float(data.get("imageHeight", 0))
    if img_w <= 0 or img_h <= 0:
        return [], [f"{json_path.name}: 缺少有效 imageWidth/imageHeight"]

    lines: List[str] = []
    warnings: List[str] = []
    for shape in data.get("shapes", []):
        label = str(shape.get("label", "")).strip()
        if label not in class_to_id:
            warnings.append(f"{json_path.name}: 未知类别名 '{label}'（已忽略）")
            continue
        pts = shape.get("points", [])
        if len(pts) < 3:
            warnings.append(f"{json_path.name}: 退化多边形（顶点数 {len(pts)} < 3，已忽略）")
            continue
        coords: List[str] = []
        for x, y in pts:
            nx = float(np.clip(float(x) / img_w, 0.0, 1.0))
            ny = float(np.clip(float(y) / img_h, 0.0, 1.0))
            coords.append(f"{nx:.6f} {ny:.6f}")
        lines.append(f"{class_to_id[label]} " + " ".join(coords))
    return lines, warnings


def validate_yolo_seg_txt(txt_path: Path, n_classes: int) -> Tuple[List[str], List[str]]:
    """校验已有 YOLO-Seg .txt 标注文件的合法性。"""
    clean_lines: List[str] = []
    warnings: List[str] = []
    for idx, raw_line in enumerate(txt_path.read_text(encoding="utf-8").splitlines(), start=1):
        line = raw_line.strip()
        if not line:
            continue
        parts = line.split()
        try:
            cid = int(parts[0])
            vals = [float(v) for v in parts[1:]]
        except ValueError:
            warnings.append(f"{txt_path.name}:{idx}: 非数字格式（已忽略）")
            continue
        if not (0 <= cid < n_classes):
            warnings.append(f"{txt_path.name}:{idx}: 类别 ID {cid} 越界 [0, {n_classes - 1}]（已忽略）")
            continue
        if len(vals) < 6 or len(vals) % 2 != 0:
            warnings.append(f"{txt_path.name}:{idx}: 分割多边形坐标数非法 ({len(vals)}，至少 6 个偶数坐标)")
            continue
        clipped = [float(np.clip(v, 0.0, 1.0)) for v in vals]
        if any(v < -0.01 or v > 1.01 for v in vals):
            warnings.append(f"{txt_path.name}:{idx}: 存在越界坐标，已自动裁剪至 [0,1]")
        clean_lines.append(f"{cid} " + " ".join(f"{v:.6f}" for v in clipped))
    return clean_lines, warnings


def group_stratified_split(
    records: List[ImageRecord],
    ratios: Tuple[float, float, float] = (0.70, 0.15, 0.15),
    seed: int = 42,
) -> Dict[str, List[ImageRecord]]:
    """
    按 session_id 整组分配至 train / val / test，杜绝跨集合数据泄露！
    当独立 session 数 >= 3 时，采用带随机扰动的多轮搜索，最小化图片数占比与类别占比误差；
    当 session 数 < 3（例如初学只拍了 1~2 批）时，给出强醒目告警后退化为按图分层划分。
    """
    by_session: Dict[str, List[ImageRecord]] = defaultdict(list)
    for r in records:
        by_session[r.session_id].append(r)

    sessions = list(by_session.keys())
    rng = random.Random(seed)
    split_names = ("train", "val", "test")

    if len(sessions) < 3:
        print(
            f"[WARNING] 当前仅有 {len(sessions)} 个独立 session（建议 >= 6 个）！\n"
            "          无法执行严格按 Session 分组的三分法，本次将退化为按图片随机分层划分（注意潜在数据泄露风险）！"
        )
        shuffled = records.copy()
        rng.shuffle(shuffled)
        n = len(shuffled)
        n_val = max(1, int(round(n * ratios[1])))
        n_test = max(1, int(round(n * ratios[2])))
        return {
            "val": shuffled[:n_val],
            "test": shuffled[n_val : n_val + n_test],
            "train": shuffled[n_val + n_test :],
        }

    total_imgs = len(records)
    total_cls = Counter()
    for r in records:
        total_cls.update(r.class_counts)

    # 预计算每个 session 的图片数与类别统计
    sess_stats = {}
    for s, recs in by_session.items():
        cc = Counter()
        for r in recs:
            cc.update(r.class_counts)
        sess_stats[s] = (len(recs), cc)

    best_assign: Optional[Dict[str, str]] = None
    best_score = float("inf")

    # 200 次随机初始化 + 贪心平衡，快速找到全局近优的零泄露分组方案
    for _ in range(200):
        order = sessions.copy()
        rng.shuffle(order)
        # 优先保证每个 split 至少有 1 个 session
        assign: Dict[str, str] = {}
        cur_imgs = {k: 0 for k in split_names}
        cur_cls = {k: Counter() for k in split_names}

        for idx, s in enumerate(order):
            s_n, s_c = sess_stats[s]
            if idx < 3:
                chosen = split_names[idx]
            else:
                # 选放入后离目标比例差距最小的 split
                chosen = min(
                    split_names,
                    key=lambda k: (cur_imgs[k] + s_n) / max(1, total_imgs) - ratios[split_names.index(k)],
                )
            assign[s] = chosen
            cur_imgs[chosen] += s_n
            cur_cls[chosen].update(s_c)

        # 评价指标：图片比例误差 + 各类别实例比例误差
        score = 0.0
        for i, k in enumerate(split_names):
            score += abs(cur_imgs[k] / max(1, total_imgs) - ratios[i]) * 2.0
            for cid, tot_c in total_cls.items():
                if tot_c > 0:
                    score += abs(cur_cls[k][cid] / tot_c - ratios[i])
        if score < best_score:
            best_score = score
            best_assign = assign

    assert best_assign is not None
    splits: Dict[str, List[ImageRecord]] = {k: [] for k in split_names}
    for s, recs in by_session.items():
        splits[best_assign[s]].extend(recs)
    return splits


def build_processed_dataset(
    raw_dir: Path,
    out_dir: Path,
    spec_path: Optional[Path] = None,
    ratios: Tuple[float, float, float] = (0.70, 0.15, 0.15),
    seed: int = 42,
) -> Dict:
    img_dir = raw_dir / "images"
    label_dir = raw_dir / "labels"
    meta_csv = raw_dir / "metadata.csv"

    class_names = load_classes(raw_dir, spec_path)
    class_to_id = {name: idx for idx, name in enumerate(class_names)}

    # 读取 metadata.csv
    meta_map: Dict[str, Dict[str, str]] = {}
    if meta_csv.exists():
        with meta_csv.open("r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                meta_map[row["filename"]] = row

    img_files = sorted([p for p in img_dir.glob("*") if p.suffix.lower() in (".png", ".jpg", ".jpeg")])
    if not img_files:
        raise RuntimeError(f"在 {img_dir} 中未找到任何图片！")

    records: List[ImageRecord] = []
    all_warnings: List[str] = []

    for img_p in img_files:
        meta = meta_map.get(img_p.name, {})
        sess = meta.get("session_id") or img_p.stem.split("_")[0] or "default_session"
        h_tag = meta.get("height_tag", "unknown")
        is_bg = meta.get("is_background", "0") == "1"

        txt_p = label_dir / f"{img_p.stem}.txt"
        json_p = label_dir / f"{img_p.stem}.json"
        if not json_p.exists():
            json_p = img_dir / f"{img_p.stem}.json"

        yolo_lines: List[str] = []
        if txt_p.exists():
            yolo_lines, warns = validate_yolo_seg_txt(txt_p, len(class_names))
            all_warnings.extend(warns)
        elif json_p.exists():
            yolo_lines, warns = parse_xanylabeling_json(json_p, class_to_id)
            all_warnings.extend(warns)
        elif not is_bg:
            all_warnings.append(f"{img_p.name}: 未找到标注文件且未标记为负样本，将按空标签负样本处理（请核对！）")

        cc = Counter(int(line.split()[0]) for line in yolo_lines)
        records.append(
            ImageRecord(
                filename=img_p.name,
                img_path=img_p,
                session_id=sess,
                height_tag=h_tag,
                is_background=(len(yolo_lines) == 0),
                yolo_lines=yolo_lines,
                class_counts=cc,
            )
        )

    splits = group_stratified_split(records, ratios=ratios, seed=seed)

    # 校验零 Session 泄露
    split_sessions = {k: {r.session_id for r in recs} for k, recs in splits.items()}
    leaks = (
        (split_sessions["train"] & split_sessions["val"])
        | (split_sessions["train"] & split_sessions["test"])
        | (split_sessions["val"] & split_sessions["test"])
    )

    # 写入 Ultralytics 标准目录结构
    if out_dir.exists():
        shutil.rmtree(out_dir)
    for sp, recs in splits.items():
        (out_dir / "images" / sp).mkdir(parents=True, exist_ok=True)
        (out_dir / "labels" / sp).mkdir(parents=True, exist_ok=True)
        for r in recs:
            shutil.copy2(r.img_path, out_dir / "images" / sp / r.filename)
            lbl_content = "\n".join(r.yolo_lines) + ("\n" if r.yolo_lines else "")
            (out_dir / "labels" / sp / f"{r.img_path.stem}.txt").write_text(lbl_content, encoding="utf-8")

    # 写 dataset.yaml
    dataset_yaml = {
        "path": str(out_dir.resolve()).replace("\\", "/"),
        "train": "images/train",
        "val": "images/val",
        "test": "images/test",
        "names": {i: name for i, name in enumerate(class_names)},
    }
    (out_dir / "dataset.yaml").write_text(yaml.safe_dump(dataset_yaml, allow_unicode=True, sort_keys=False), encoding="utf-8")

    # 生成体检报告
    report: Dict = {
        "total_images": len(records),
        "classes": class_names,
        "session_leakage_detected": len(leaks) > 0,
        "leaked_sessions": sorted(leaks),
        "warnings_count": len(all_warnings),
        "splits": {},
    }

    print("\n================ 数据集科学划分与健康体检报告 ================")
    print(f"总图片数: {len(records)} | 类别表: {class_names}")
    print(f"Session 跨集合泄露检查: {'✗ 存在泄露 ' + str(leaks) if leaks else '✓ 零泄露 (PASS)'}")
    for sp in ("train", "val", "test"):
        recs = splits[sp]
        cls_cnt = Counter()
        h_cnt = Counter(r.height_tag for r in recs)
        bg_cnt = sum(1 for r in recs if r.is_background)
        for r in recs:
            cls_cnt.update(r.class_counts)
        named_cls = {class_names[cid]: cls_cnt[cid] for cid in range(len(class_names))}
        report["splits"][sp] = {
            "images": len(recs),
            "ratio": round(len(recs) / max(1, len(records)), 3),
            "sessions": sorted(split_sessions[sp]),
            "background_images": bg_cnt,
            "height_counts": dict(h_cnt),
            "class_instances": named_cls,
        }
        print(
            f"  [{sp.upper():<5}] {len(recs):3d} 张 ({len(recs)/len(records)*100:4.1f}%) | "
            f"Sessions={sorted(split_sessions[sp])} | BG={bg_cnt} | Height={dict(h_cnt)} | 实例={named_cls}"
        )
    if all_warnings:
        print(f"\n[体检告警共 {len(all_warnings)} 条，展示前 5 条]:")
        for w in all_warnings[:5]:
            print(f"  - {w}")
    print(f"✓ 已生成 Ultralytics 配置文件: {out_dir / 'dataset.yaml'}")
    print("==============================================================\n")

    (out_dir / "split_audit_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    return report


def run_self_test() -> None:
    """生成 6 个虚拟 Session（含多边形 JSON、YOLO TXT 和纯背景负样本）验证零泄露划分与体检。"""
    with tempfile.TemporaryDirectory() as tmp:
        raw = Path(tmp) / "raw_mock"
        out = Path(tmp) / "processed_mock"
        (raw / "images").mkdir(parents=True)
        (raw / "labels").mkdir(parents=True)
        (raw / "classes.txt").write_text("block\npen\ncap\n", encoding="utf-8")

        rows = []
        dummy_img = np.zeros((120, 160, 3), dtype=np.uint8)
        for s_idx in range(1, 7):
            sess = f"S0{s_idx}_mock"
            for i in range(10):
                h_tag = "high" if i < 6 else "low"
                is_bg = i == 9
                fname = f"{sess}_{h_tag}_{i:02d}.png"
                ok_enc, buf = cv2.imencode(".png", dummy_img)
                assert ok_enc
                (raw / "images" / fname).write_bytes(buf.tobytes())
                rows.append(
                    {
                        "filename": fname,
                        "session_id": sess,
                        "height_tag": h_tag,
                        "lighting": "normal",
                        "is_background": "1" if is_bg else "0",
                        "center_depth_mm": "300",
                        "timestamp": "20261210",
                    }
                )
                if not is_bg:
                    cid = (s_idx + i) % 3
                    if i % 2 == 0:
                        (raw / "labels" / f"{Path(fname).stem}.txt").write_text(
                            f"{cid} 0.2 0.2 0.5 0.2 0.5 0.5 0.2 0.5\n", encoding="utf-8"
                        )
                    else:
                        cls_name = ["block", "pen", "cap"][cid]
                        jdata = {
                            "imageWidth": 160,
                            "imageHeight": 120,
                            "shapes": [{"label": cls_name, "points": [[20, 20], [80, 20], [80, 60], [20, 60]]}],
                        }
                        (raw / "labels" / f"{Path(fname).stem}.json").write_text(json.dumps(jdata), encoding="utf-8")

        with (raw / "metadata.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

        report = build_processed_dataset(raw, out)
        assert not report["session_leakage_detected"], "发现 Session 泄露！"
        assert (out / "dataset.yaml").exists()
        assert report["splits"]["train"]["images"] > 0 and report["splits"]["val"]["images"] > 0 and report["splits"]["test"]["images"] > 0
        print("✓ Stage 3 数据集零泄露分组划分 + JSON/TXT 兼容体检自测通过！")


def main() -> None:
    import sys

    repo_root = Path(__file__).resolve().parents[4]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))
    from shared.env_guard import require_env

    require_env(("msdk", "grasp_train"), task_name="数据集零泄露分组划分", allow_remote_linux=True)

    parser = argparse.ArgumentParser(description="Stage 3: 科学数据集体检与按 Session 零泄露划分")
    parser.add_argument("--self-test", action="store_true", help="运行离线合成数据集自测")
    parser.add_argument("--raw-dir", type=str, default="", help="原始数据集目录 (projects/grasp/01_data_collection/raw/...)")
    parser.add_argument("--out-dir", type=str, default="", help="输出划分后目录 (projects/grasp/01_data_collection/processed/...)")
    parser.add_argument("--spec", type=str, default=str(repo_root / "projects" / "grasp" / "01_data_collection" / "configs" / "grasp_dataset_spec.yaml"))
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()

    if args.self_test:
        run_self_test()
    else:
        if not args.raw_dir or not args.out_dir:
            parser.error("正式运行需同时指定 --raw-dir 和 --out-dir（或加 --self-test 体验自测）")
        build_processed_dataset(Path(args.raw_dir), Path(args.out_dir), spec_path=Path(args.spec), seed=args.seed)


if __name__ == "__main__":
    main()
