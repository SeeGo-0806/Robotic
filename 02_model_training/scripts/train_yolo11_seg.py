"""
train_yolo11_seg.py — Stage 4：RTX 3060 6GB 训练 YOLO11-Seg + 验证集监控 + 测试集闭卷盲评 + 自动导出 ONNX

请务必在独立 CUDA 训练环境 `grasp_train` 中运行（不要破坏 `msdk` 环境）：
    C:\\AGY\\Miniconda3\\envs\\grasp_train\\python.exe C:\\Robotic\\02_model_training\\scripts\\train_yolo11_seg.py ^
        --data C:\\Robotic\\01_data_collection\\processed\\20261210_grasp_v1\\dataset.yaml ^
        --run-name grasp_v1_yolo11s

完整流程：
    1. 加载 RTX 3060 6GB 超参数配置（02_model_training/configs/yolo11_seg_rtx3060.yaml）；
    2. 用 Train 集训练、每个 Epoch 在 Val 集评估并保存最佳权重 best.pt；
    3. 训练结束后，用【全程未参与调参的 Test 集】做唯一一次闭卷测试，输出无偏 mAP50(M) / mAP50-95(M)；
    4. 自动导出轻量化 best.onnx 并复制到 `03_inference_deploy/models/<run-name>.onnx`，供 `msdk` 真机直接部署！
"""

from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path
from typing import Any, Dict

import yaml

DEFAULT_CFG_PATH = Path(r"C:\Robotic\02_model_training\configs\yolo11_seg_rtx3060.yaml")
LOGS_ROOT = Path(r"C:\Robotic\02_model_training\logs")
CKPT_ROOT = Path(r"C:\Robotic\02_model_training\checkpoints")
DEPLOY_MODELS_ROOT = Path(r"C:\Robotic\03_inference_deploy\models")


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

    model = YOLO(model_name)
    train_res = model.train(
        data=str(data_yaml),
        project=str(LOGS_ROOT),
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
    CKPT_ROOT.mkdir(parents=True, exist_ok=True)
    ckpt_dst = CKPT_ROOT / f"{args.run_name}_best.pt"
    shutil.copy2(best_pt, ckpt_dst)

    # === 关键步骤：使用全程封存的 Test 集进行闭卷最终评估 ===
    print("\n--- 正在使用独立测试集 (TEST split) 进行最终闭卷盲评 ---")
    best_model = YOLO(str(best_pt))
    test_metrics = best_model.val(
        data=str(data_yaml),
        split="test",
        imgsz=int(cfg.get("imgsz", 640)),
        device=device,
        project=str(LOGS_ROOT),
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
    DEPLOY_MODELS_ROOT.mkdir(parents=True, exist_ok=True)
    deploy_onnx = DEPLOY_MODELS_ROOT / f"{args.run_name}.onnx"
    shutil.copy2(Path(onnx_out), deploy_onnx)
    # 同步复制一份类别表元数据，方便部署脚本不依赖 ultralytics 也能读出类别名
    data_cfg = yaml.safe_load(data_yaml.read_text(encoding="utf-8"))
    meta_dst = DEPLOY_MODELS_ROOT / f"{args.run_name}_meta.json"
    summary["deploy_onnx"] = str(deploy_onnx)
    summary["imgsz"] = int(cfg.get("imgsz", 640))
    summary["names"] = data_cfg.get("names", {})
    meta_dst.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")

    print(f"✓ 已就绪上线部署权重: {deploy_onnx}")
    print(f"✓ 已保存部署元数据  : {meta_dst}")
    print(f"✓ 请打开 {run_dir / 'results.png'} 与 confusion_matrix.png 复查训练曲线，并登记至 docs/experiment_log.md！")


def main() -> None:
    parser = argparse.ArgumentParser(description="Stage 4: YOLO11-Seg 训练 + Test 盲评 + ONNX 导出")
    parser.add_argument("--data", type=str, required=True, help="processed/.../dataset.yaml 路径")
    parser.add_argument("--run-name", type=str, default="grasp_v1_yolo11s", help="本次实验名")
    parser.add_argument("--config", type=str, default=str(DEFAULT_CFG_PATH), help="训练超参数 yaml")
    parser.add_argument("--model", type=str, default="", help="覆盖预训练模型（如 yolo11n-seg.pt）")
    parser.add_argument("--epochs", type=int, default=0, help="覆盖训练轮数（0=使用配置文件）")
    parser.add_argument("--device", type=str, default="", help="覆盖训练设备（如 0 或 cpu）")
    args = parser.parse_args()
    run_training_pipeline(args)


if __name__ == "__main__":
    main()
