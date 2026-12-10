"""
train_yolo11_seg.py — Stage 4：YOLO11-Seg 训练（支持本机 RTX 3060 与远程 Ubuntu RTX 5070 Ti ZZZ 零改造无缝切换）

本机运行（务必在独立 CUDA 训练环境 `grasp_train` 中运行，不要破坏 `msdk` 环境）：
    C:\\AGY\\Miniconda3\\envs\\grasp_train\\python.exe C:\\Robotic\\projects\\grasp\\02_model_training\\scripts\\train_yolo11_seg.py ^
        --data C:\\Robotic\\projects\\grasp\\01_data_collection\\processed\\20261210_grasp_v1\\dataset.yaml ^
        --run-name grasp_v1_yolo11s

远程 Ubuntu 5070 Ti（通过 `zzz` 提交时自动读取 `$ZZZ_DATA_DIR` 与 `$ZZZ_OUTPUT_DIR`）：
    python train_yolo11_seg.py --config configs/yolo11_seg_rtx5070ti.yaml --run-name grasp_v1_5070ti

完整流程：
    1. 加载超参数配置（本机默认 yolo11_seg_rtx3060.yaml，远程可选 yolo11_seg_rtx5070ti.yaml）；
    2. 用 Train 集训练、每个 Epoch 在 Val 集评估并保存最佳权重 best.pt；
    3. 训练结束后，用【全程未参与调参的 Test 集】做唯一一次闭卷测试，输出无偏 mAP50(M) / mAP50-95(M)；
    4. 自动导出轻量化 best.onnx 并输出到部署目录（本机为 `projects/grasp/03_inference_deploy/models/`，远程为 `$ZZZ_OUTPUT_DIR/deploy_models/`）。
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
from pathlib import Path
from typing import Any, Dict

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
TRAIN_ROOT = SCRIPT_DIR.parent
GRASP_ROOT = TRAIN_ROOT.parent
REPO_ROOT = GRASP_ROOT.parent.parent if (GRASP_ROOT.parent.parent / "shared").exists() else TRAIN_ROOT
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

DEFAULT_CFG_PATH = TRAIN_ROOT / "configs" / "yolo11_seg_rtx3060.yaml"
LOGS_ROOT = TRAIN_ROOT / "logs"
CKPT_ROOT = TRAIN_ROOT / "checkpoints"
DEPLOY_MODELS_ROOT = GRASP_ROOT / "03_inference_deploy" / "models"


def load_train_config(path: Path) -> Dict[str, Any]:
    return yaml.safe_load(path.read_text(encoding="utf-8")) or {}


def run_training_pipeline(args: argparse.Namespace) -> None:
    import torch
    from ultralytics import YOLO

    if not torch.cuda.is_available() and str(args.device) != "cpu":
        raise RuntimeError(
            "当前 Python 环境的 PyTorch 未启用 CUDA！\n"
            "请按 docs/project_d405_grasp_framework.md 第 5.1 节在独立 `grasp_train` 环境中运行本脚本，"
            "或显式加 `--device cpu` 仅做小规模调试。"
        )

    cfg = load_train_config(Path(args.config))
    aug = cfg.get("augment", {})
    exp = cfg.get("export", {})
    data_yaml = Path(args.data).resolve()
    if not data_yaml.exists():
        raise FileNotFoundError(f"未找到 dataset.yaml: {data_yaml}")

    model_name = args.model or cfg.get("model", "yolo11s-seg.pt")
    device = args.device if args.device != "" else cfg.get("device", 0)
    epochs = args.epochs if args.epochs > 0 else int(cfg.get("epochs", 100))

    print("\n================ Stage 4: YOLO11-Seg 训练启动 ================")
    print(f"GPU/Device : {torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'CPU'} (device={device})")
    print(f"基础权重   : {model_name} (COCO 预训练迁移学习)")
    print(f"数据集配置 : {data_yaml}")
    print(f"实验名称   : {args.run_name} | epochs={epochs} | batch={cfg.get('batch', 8)} | imgsz={cfg.get('imgsz', 640)}")
    print("==============================================================\n")

    zzz_out = os.environ.get("ZZZ_OUTPUT_DIR", "").strip()
    if args.output_dir:
        out_base = Path(args.output_dir).resolve()
        logs_root = out_base / "logs"
        ckpt_root = out_base / "checkpoints"
        deploy_models_root = out_base / "deploy_models"
    elif zzz_out:
        out_base = Path(zzz_out).resolve()
        logs_root = out_base / "logs"
        ckpt_root = out_base / "checkpoints"
        deploy_models_root = out_base / "deploy_models"
    else:
        logs_root = LOGS_ROOT
        ckpt_root = CKPT_ROOT
        deploy_models_root = DEPLOY_MODELS_ROOT

    # 兼容远程 Linux / ZZZ：若 dataset.yaml 内 path 是 Windows 路径，则生成指向当前目录的运行时副本
    data_cfg_raw = yaml.safe_load(data_yaml.read_text(encoding="utf-8")) or {}
    declared_path = str(data_cfg_raw.get("path", ""))
    effective_data_yaml = data_yaml
    if declared_path and (":\\" in declared_path or not Path(declared_path).exists()):
        logs_root.mkdir(parents=True, exist_ok=True)
        patched_cfg = dict(data_cfg_raw)
        patched_cfg["path"] = str(data_yaml.parent.resolve())
        effective_data_yaml = logs_root / f"{args.run_name}_dataset_runtime.yaml"
        effective_data_yaml.write_text(yaml.safe_dump(patched_cfg, sort_keys=False, allow_unicode=True), encoding="utf-8")

    model = YOLO(model_name)
    train_res = model.train(
        data=str(effective_data_yaml),
        project=str(logs_root),
        name=args.run_name,
        exist_ok=True,
        epochs=epochs,
        patience=int(cfg.get("patience", 30)),
        batch=int(cfg.get("batch", 8)),
        imgsz=int(cfg.get("imgsz", 640)),
        workers=int(cfg.get("workers", 4)),
        device=device,
        amp=bool(cfg.get("amp", True)),
        cos_lr=bool(cfg.get("cos_lr", True)),
        optimizer=str(cfg.get("optimizer", "auto")),
        lr0=float(cfg.get("lr0", 0.01)),
        lrf=float(cfg.get("lrf", 0.01)),
        weight_decay=float(cfg.get("weight_decay", 0.0005)),
        close_mosaic=int(cfg.get("close_mosaic", 10)),
        # 桌面抓取定制增强（Ultralytics 自动只在 Train 上启用，Val/Test 保持原图）
        degrees=float(aug.get("degrees", 180.0)),
        translate=float(aug.get("translate", 0.15)),
        scale=float(aug.get("scale", 0.50)),
        fliplr=float(aug.get("fliplr", 0.5)),
        flipud=float(aug.get("flipud", 0.5)),
        hsv_h=float(aug.get("hsv_h", 0.015)),
        hsv_s=float(aug.get("hsv_s", 0.5)),
        hsv_v=float(aug.get("hsv_v", 0.4)),
        mosaic=float(aug.get("mosaic", 1.0)),
        copy_paste=float(aug.get("copy_paste", 0.2)),
        erasing=float(aug.get("erasing", 0.15)),
        plots=True,
    )

    run_dir = Path(train_res.save_dir)
    best_pt = run_dir / "weights" / "best.pt"
    if not best_pt.exists():
        raise RuntimeError(f"训练结束但未找到最佳权重: {best_pt}")

    # 备份 best.pt 到 checkpoints/
    ckpt_root.mkdir(parents=True, exist_ok=True)
    ckpt_dst = ckpt_root / f"{args.run_name}_best.pt"
    shutil.copy2(best_pt, ckpt_dst)

    # === 关键步骤：使用全程封存的 Test 集进行闭卷最终评估 ===
    print("\n--- 正在使用独立测试集 (TEST split) 进行最终闭卷盲评 ---")
    best_model = YOLO(str(best_pt))
    test_metrics = best_model.val(
        data=str(effective_data_yaml),
        split="test",
        imgsz=int(cfg.get("imgsz", 640)),
        device=device,
        project=str(logs_root),
        name=f"{args.run_name}_test_eval",
        exist_ok=True,
    )

    summary = {
        "run_name": args.run_name,
        "base_model": model_name,
        "best_pt": str(ckpt_dst),
        "test_box_mAP50": round(float(test_metrics.box.map50), 4),
        "test_box_mAP50_95": round(float(test_metrics.box.map), 4),
        "test_mask_mAP50": round(float(test_metrics.seg.map50), 4),
        "test_mask_mAP50_95": round(float(test_metrics.seg.map), 4),
    }
    print("\n================ 测试集闭卷最终成绩 ================")
    for k, v in summary.items():
        print(f"  {k:<22}: {v}")
    print("====================================================")

    # === 导出 ONNX 并复制到 03_inference_deploy/models/ ===
    print("\n--- 正在导出轻量化 ONNX 部署权重 ---")
    onnx_out = best_model.export(
        format=str(exp.get("format", "onnx")),
        imgsz=int(cfg.get("imgsz", 640)),
        opset=int(exp.get("opset", 12)),
        simplify=bool(exp.get("simplify", True)),
        dynamic=bool(exp.get("dynamic", False)),
    )
    deploy_models_root.mkdir(parents=True, exist_ok=True)
    deploy_onnx = deploy_models_root / f"{args.run_name}.onnx"
    shutil.copy2(Path(onnx_out), deploy_onnx)
    # 同步复制一份类别表元数据，方便部署脚本不依赖 ultralytics 也能读出类别名
    data_cfg = yaml.safe_load(data_yaml.read_text(encoding="utf-8"))
    meta_dst = deploy_models_root / f"{args.run_name}_meta.json"
    summary["deploy_onnx"] = str(deploy_onnx)
    summary["imgsz"] = int(cfg.get("imgsz", 640))
    summary["names"] = data_cfg.get("names", {})
    meta_dst.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")

    print(f"✓ 已就绪上线部署权重: {deploy_onnx}")
    print(f"✓ 已保存部署元数据  : {meta_dst}")
    print(f"✓ 请打开 {run_dir / 'results.png'} 与 confusion_matrix.png 复查训练曲线，并登记至 docs/experiment_log.md！")


def main() -> None:
    if (REPO_ROOT / "shared" / "env_guard.py").exists():
        from shared.env_guard import require_env

        require_env("grasp_train", task_name="YOLO11-Seg 模型训练", allow_remote_linux=True)

    zzz_data = os.environ.get("ZZZ_DATA_DIR", "").strip()
    default_data = str(Path(zzz_data) / "dataset.yaml") if zzz_data else ""

    parser = argparse.ArgumentParser(description="Stage 4: YOLO11-Seg 训练 + Test 盲评 + ONNX 导出")
    parser.add_argument("--data", type=str, default=default_data, help="processed/.../dataset.yaml 路径（远程 ZZZ 自动读取 $ZZZ_DATA_DIR/dataset.yaml）")
    parser.add_argument("--run-name", type=str, default="grasp_v1_yolo11s", help="本次实验名")
    parser.add_argument("--config", type=str, default=str(DEFAULT_CFG_PATH), help="训练超参数 yaml")
    parser.add_argument("--output-dir", type=str, default="", help="覆盖输出目录（默认自动识别 $ZZZ_OUTPUT_DIR 或本机 projects/grasp/）")
    parser.add_argument("--model", type=str, default="", help="覆盖预训练模型（如 yolo11n-seg.pt）")
    parser.add_argument("--epochs", type=int, default=0, help="覆盖训练轮数（0=使用配置文件）")
    parser.add_argument("--device", type=str, default="", help="覆盖训练设备（如 0 或 cpu）")
    args = parser.parse_args()
    if not args.data:
        parser.error("请通过 --data 指定 dataset.yaml 路径（或在 ZZZ 远程任务中挂载数据集以注入 $ZZZ_DATA_DIR）")
    run_training_pipeline(args)


if __name__ == "__main__":
    main()
