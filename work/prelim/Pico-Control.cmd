@echo off
setlocal
chcp 65001 >nul
title 小车控制 - PicoClaw-Car
echo 正在检查小车。窗口打开只查状态，按 S 重连，按 R 回车才会跑一轮。
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoLogo -NoProfile -ExecutionPolicy RemoteSigned -File "%~dp0Pico-Panel.ps1" -Mode panel
if errorlevel 1 pause
