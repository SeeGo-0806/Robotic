@echo off
chcp 936 >nul
title 远程 Ubuntu RTX 5070 Ti 联机体检 [工具: zzz]
powershell -NoProfile -ExecutionPolicy Bypass -File "C:\Robotic\workspaces\launchers\run_task.ps1" zzz-check
pause
