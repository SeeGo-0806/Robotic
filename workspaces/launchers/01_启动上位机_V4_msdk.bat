@echo off
chcp 936 >nul
title Alicia-M 上位机 V4 [环境: msdk]
powershell -NoProfile -ExecutionPolicy Bypass -File "C:\Robotic\workspaces\launchers\run_task.ps1" studio
pause
