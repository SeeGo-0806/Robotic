"""
shared/env_guard.py — Robotic 工作区四重防错护栏（运行时环境校验 + 统一路径底座）

核心设计原则：
1. 本机 Windows 按 3 套清晰环境隔离：
   - `msdk`        : 上位机 (apps/studio) + 原厂SDK/课程 (tutorials/) + D405采图 + ONNX真机部署
   - `grasp_train` : 本机标注 (X-AnyLabeling) + RTX 3060 轻量试训 / ONNX 导出 (projects/grasp/02_model_training)
   - `zzz`         : 独立全局 CLI (远程提交至 Ubuntu RTX 5070 Ti)
2. 如果脚本在错误环境下运行，立刻清晰报错并给出精确切换命令，防止依赖冲突或误操作硬件。
3. 当脚本运行在远程 Ubuntu 5070 Ti（检测到 `ZZZ_JOB_ID` 或非 Windows Linux 环境）时，
   自动放行远程训练环境校验（例如 Ubuntu 上的 `train5070` / `train5070_yolo`）。
"""

from __future__ import annotations

import os
import sys
from pathlib import Path
from typing import Iterable

# ==============================================================================
# 1. 统一物理路径底座（全部由本文件自动推导，杜绝散落硬编码）
# ==============================================================================
ROBOTIC_ROOT = Path(__file__).resolve().parent.parent

APPS_DIR = ROBOTIC_ROOT / "apps"
STUDIO_DIR = APPS_DIR / "studio"
PACKAGES_DIR = ROBOTIC_ROOT / "packages"
ROBOT_CORE_DIR = PACKAGES_DIR / "robot_core"

PROJECTS_DIR = ROBOTIC_ROOT / "projects"
GRASP_ROOT = PROJECTS_DIR / "grasp"
GRASP_DATA_DIR = GRASP_ROOT / "01_data_collection"
GRASP_TRAIN_DIR = GRASP_ROOT / "02_model_training"
GRASP_DEPLOY_DIR = GRASP_ROOT / "03_inference_deploy"
AUTO_REAL2SIM_ROOT = PROJECTS_DIR / "auto_real2sim"

TUTORIALS_DIR = ROBOTIC_ROOT / "tutorials"
VENDOR_SDK_DIR = TUTORIALS_DIR / "vendor_sdk"
MY_COURSES_DIR = TUTORIALS_DIR / "my_courses"

REMOTE_TRAIN_DIR = ROBOTIC_ROOT / "remote_train"

HARDWARE_DIR = ROBOTIC_ROOT / "hardware"
SAFETY_YAML_PATH = HARDWARE_DIR / "configs" / "safety_limits.yaml"
CALIB_YAML_PATH = HARDWARE_DIR / "calibration" / "workbench_sim2real.yaml"
SYSID_YAML_PATH = HARDWARE_DIR / "calibration" / "dynamics_sysid.yaml"
HAND_EYE_SAMPLES_JSON = HARDWARE_DIR / "calibration" / "hand_eye_samples.json"

RUNTIME_LOGS_DIR = ROBOTIC_ROOT / "runtime_logs"

# 本机标准 Python 解释器路径提示（仅用于报错引导）
ENV_PYTHON_HINTS = {
    "msdk": r"C:\AGY\Miniconda3\envs\msdk\python.exe",
    "grasp_train": r"C:\AGY\Miniconda3\envs\grasp_train\python.exe",
}

ENV_PURPOSE_HINTS = {
    "msdk": "上位机 V4 / 双臂真机控制 / 原厂SDK与课程 / D405采图 / ONNX真机部署",
    "grasp_train": "本机 RTX 3060 YOLO11-Seg 训练 / 导出 ONNX / X-AnyLabeling 标注",
}


def ensure_import_paths() -> None:
    """确保 C:\\Robotic、C:\\Robotic\\apps 与 C:\\Robotic\\packages\\robot_core 在 sys.path 中。"""
    for p in (str(ROBOTIC_ROOT), str(APPS_DIR), str(ROBOT_CORE_DIR)):
        if p not in sys.path:
            sys.path.insert(0, p)


def prepare_runtime_logs_dir() -> Path:
    """确保统一日志目录存在，便于将 SDK 杂散日志集中收口。"""
    RUNTIME_LOGS_DIR.mkdir(parents=True, exist_ok=True)
    return RUNTIME_LOGS_DIR


def get_current_env_name() -> str:
    """可靠检测当前 Python 所属的 Conda/venv 环境名（不依赖终端是否执行过 conda activate）。"""
    exe_parts = [p.lower() for p in Path(sys.executable).resolve().parts]
    if "envs" in exe_parts:
        idx = exe_parts.index("envs")
        if idx + 1 < len(exe_parts):
            return Path(sys.executable).resolve().parts[idx + 1]
    conda_env = os.environ.get("CONDA_DEFAULT_ENV", "").strip()
    if conda_env:
        return conda_env
    if ".venv" in exe_parts or "venv" in exe_parts:
        return ".venv"
    return "base/system"


def require_env(
    expected: str | Iterable[str],
    *,
    task_name: str = "",
    allow_remote_linux: bool = False,
) -> None:
    """
    运行时环境防错护栏：若当前 Python 环境不匹配，立即阻断并打印准确切换命令。

    逃生开关：
    - 设置环境变量 `ROBOTIC_SKIP_ENV_CHECK=1` 可临时跳过校验（仅限调试/CI）。
    - 当 `allow_remote_linux=True` 且检测到 `ZZZ_JOB_ID` 或非 Windows Linux 机器时自动放行，
      以兼容远程 Ubuntu RTX 5070 Ti（如 `train5070` / `train5070_yolo`）。
    """
    if os.environ.get("ROBOTIC_SKIP_ENV_CHECK", "").strip() == "1":
        return

    if allow_remote_linux and (os.environ.get("ZZZ_JOB_ID") or sys.platform != "win32"):
        return

    allowed = [expected] if isinstance(expected, str) else list(expected)
    allowed_lower = {e.lower() for e in allowed}
    current = get_current_env_name()

    if current.lower() in allowed_lower:
        return

    primary = allowed[0]
    hint_py = ENV_PYTHON_HINTS.get(primary, f"conda activate {primary} && python")
    purpose = ENV_PURPOSE_HINTS.get(primary, primary)
    script_path = Path(sys.argv[0]).resolve() if sys.argv else Path("<script.py>")
    task_label = f"【{task_name}】" if task_name else ""

    msg = (
        "\n"
        "========================================================================\n"
        f"[ENV GUARD 拦截] 当前环境不匹配，已阻止运行{task_label}！\n"
        "------------------------------------------------------------------------\n"
        f"  当前 Python 环境 : {current} ({sys.executable})\n"
        f"  要求 Python 环境 : {' / '.join(allowed)} ({purpose})\n"
        "------------------------------------------------------------------------\n"
        "  请改用以下命令运行：\n"
        f"    conda activate {primary}\n"
        f"    python \"{script_path}\"\n"
        "  或直接指定解释器：\n"
        f"    \"{hint_py}\" \"{script_path}\"\n"
        "  （推荐使用 C:\\Robotic\\workspaces\\launchers\\ 下的一键启动器）\n"
        "========================================================================\n"
    )
    sys.stderr.write(msg)
    sys.exit(2)
