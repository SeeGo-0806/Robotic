"""
launch_studio.py — Alicia-M v1.2 实验室工程上位机 V4 根目录统一启动入口

启动方式：
    conda activate msdk
    python C:\\Robotic\\launch_studio.py
    （或在 VS Code 中直接打开本文件按 F5 / 点击右上角 ▶️）

可选参数：
    --legacy-tk     回退启动 V3.2 旧版 Tkinter 界面
    --no-viewer     不弹出独立 MuJoCo 3D 窗口（无头/快速调试模式）

V4 核心特性：
    1. PySide6 (Qt6) + PyQtGraph 现代化工程上位机，支持真机 MuJoCo 3D 1:1 实时数字孪生同步
    2. 真实腕部 RealSense D405 RGB + 对齐深度双画幅（独立线程取流 + 点击反投影 3D + 拖拽框选工作区）
    3. Synria 官方 `tactile_sdk` 60 点双指电子皮肤热插拔驱动（串口扫描 + 动态归零 + 断线优雅降级）
    4. 7 电机逐关节 MIT 增益 + 重力前馈补偿 + 40 Hz 平滑轨迹流控 + 高空安全小幅阶跃自动校准向导
    5. Sim-to-Real FK 结构一致性核验 + 渐进式眼在手上标定 + 腕部 D405 多工作区自动发现与围栏联动
"""

from __future__ import annotations

import argparse
import multiprocessing as mp
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


if __name__ == "__main__":
    mp.freeze_support()
    parser = argparse.ArgumentParser(description="Alicia-M v1.2 实验室工程上位机 V4")
    parser.add_argument("--legacy-tk", action="store_true", help="回退启动 V3.2 旧版 Tkinter 界面")
    parser.add_argument("--no-viewer", action="store_true", help="不弹出 MuJoCo 3D 窗口")
    args = parser.parse_args()

    if args.legacy_tk:
        from studio.ui.studio_app import launch

        launch(launch_viewer=not args.no_viewer)
    else:
        from studio.ui_qt.main_window import launch_qt_studio

        sys.exit(launch_qt_studio(launch_viewer=not args.no_viewer))
