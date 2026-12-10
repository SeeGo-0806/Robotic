@echo off
chcp 936 >nul
title Stage 1 D405 数据集采集 [环境: msdk]
powershell -NoProfile -ExecutionPolicy Bypass -File "C:\Robotic\workspaces\launchers\run_task.ps1" capture
pause
