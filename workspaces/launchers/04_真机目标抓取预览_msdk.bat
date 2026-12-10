@echo off
chcp 936 >nul
title Stage 5 真机视觉抓取安全预览 [环境: msdk]
powershell -NoProfile -ExecutionPolicy Bypass -File "C:\Robotic\workspaces\launchers\run_task.ps1" grasp-dry
pause
