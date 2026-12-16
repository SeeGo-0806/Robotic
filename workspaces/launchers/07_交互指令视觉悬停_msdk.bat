@echo off
title 交互指令视觉悬停控制台 (环境: msdk)
set "MSDK_PY=C:\AGY\Miniconda3\envs\msdk\python.exe"
set "SCRIPT=C:\Robotic\projects\grasp\03_inference_deploy\scripts\interactive_hover_console.py"
cd /d "C:\Robotic\runtime_logs"
echo ============================================================
echo   终端交互指令 + D405 实时画面「视觉定位悬停」控制台
echo   锁定环境: msdk (请确保已关闭上位机和 RealSense Viewer)
echo   [1] 真机实时悬停控制模式 (夹爪全张、不下探接触、安全护栏)
echo   [2] 只读预演模式 (--dry-run，不移动真机)
echo ============================================================
set /p mode=请选择模式 (1 或 2，默认 1): 
if "%mode%"=="2" (
    "%MSDK_PY%" "%SCRIPT%" --dry-run
) else (
    "%MSDK_PY%" "%SCRIPT%"
)
if errorlevel 1 pause
