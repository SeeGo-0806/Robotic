@echo off
chcp 936 >nul
title 打开 Ubuntu RTX 5070 远程训练控制台 [ZZZ]
powershell -NoProfile -ExecutionPolicy Bypass -File "C:\Robotic\remote_train\scripts\open_5070_console.ps1"
pause
