@echo off
title Stage 2 - X-AnyLabeling SAM 标注 (环境: grasp_train)
set "CONDA_ENV=C:\AGY\Miniconda3\envs\grasp_train"
set "PATH=%CONDA_ENV%;%CONDA_ENV%\Scripts;%CONDA_ENV%\Library\bin;%PATH%"
set "DS_DIR=C:\Robotic\projects\grasp\01_data_collection\raw\20261210_grasp_v1"
echo ============================================================
echo   Stage 2: X-AnyLabeling (SAM 半自动实例分割标注)
echo   锁定环境: grasp_train (不影响 msdk)
echo   图片目录: %DS_DIR%\images
echo   标注输出: %DS_DIR%\labels
echo ============================================================
"%CONDA_ENV%\Scripts\xanylabeling.exe" --filename "%DS_DIR%\images" --output "%DS_DIR%\labels" --labels "%DS_DIR%\classes.txt" --autosave --nodata --no-auto-update-check
if errorlevel 1 pause
