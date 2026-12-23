@echo off
title 模块化视觉与 6-DoF 抓取控制台 V6 (环境: msdk)
set "MSDK_PY=C:\AGY\Miniconda3\envs\msdk\python.exe"
set "SCRIPT=C:\Robotic\projects\grasp\03_inference_deploy\scripts\interactive_hover_console.py"
cd /d "C:\Robotic\runtime_logs"
echo ============================================================
echo   模块化视觉 & 6-DoF 抓取控制台 V6 (基于 robot_core)
echo   锁定环境: msdk (请确保已关闭上位机和 RealSense Viewer)
echo   [1] 真机模式 - 直接加载默认识别模型与默认俯抓预测器
echo   [2] 真机模式 - 启动前手动选择识别模型与抓取预测器 (--select)
echo   [3] 只读预演模式 (--dry-run，连相机与压触，绝不驱动电机)
echo   [4] 零硬件联调模式 (--mock，使用 mock_robot_dev.yaml)
echo ============================================================
set /p mode=请选择模式 (1/2/3/4，默认 1): 
if "%mode%"=="2" (
    "%MSDK_PY%" "%SCRIPT%" --select
) else if "%mode%"=="3" (
    "%MSDK_PY%" "%SCRIPT%" --dry-run
) else if "%mode%"=="4" (
    "%MSDK_PY%" "%SCRIPT%" --mock
) else (
    "%MSDK_PY%" "%SCRIPT%"
)
if errorlevel 1 pause