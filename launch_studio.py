"""
launch_studio.py — Alicia-M v1.2 实验室工程上位机 V4 统一启动入口

推荐启动方式：
    直接双击 C:\\Robotic\\workspaces\\launchers\\01_启动上位机_V4.bat
    或在终端执行：
        conda activate msdk
        python C:\\Robotic\\launch_studio.py
        （或 python C:\\Robotic\\apps\\studio\\launch_studio.py）

可选参数：
    --legacy-tk     回退启动 V3.2 旧版 Tkinter 界面
    --no-viewer     不弹出独立 MuJoCo 3D 窗口（无头/快速调试模式）
"""

from __future__ import annotations

import argparse
import multiprocessing as mp
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
APPS_DIR = ROOT / "apps"
for _p in (str(ROOT), str(APPS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)


def main() -> int:
    mp.freeze_support()

    from shared.env_guard import prepare_runtime_logs_dir, require_env

    require_env("msdk", task_name="Alicia-M 实验室上位机 V4")
    # 收口 SDK 运行日志到统一目录，避免在任意工作目录散落 logs/
    os.chdir(prepare_runtime_logs_dir())

    parser = argparse.ArgumentParser(description="Alicia-M v1.2 实验室工程上位机 V4")
    parser.add_argument("--legacy-tk", action="store_true", help="回退启动 V3.2 旧版 Tkinter 界面")
    parser.add_argument("--no-viewer", action="store_true", help="不弹出 MuJoCo 3D 窗口")
    args = parser.parse_args()

    if args.legacy_tk:
        from studio.ui.studio_app import launch

        launch(launch_viewer=not args.no_viewer)
        return 0

    from studio.ui_qt.main_window import launch_qt_studio

    return int(launch_qt_studio(launch_viewer=not args.no_viewer))


if __name__ == "__main__":
    sys.exit(main())
