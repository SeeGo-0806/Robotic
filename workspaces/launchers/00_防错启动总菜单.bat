@echo off
chcp 936 >nul
title Robotic 统一防错启动菜单
powershell -NoProfile -ExecutionPolicy Bypass -File "C:\Robotic\workspaces\launchers\run_task.ps1" menu
pause
