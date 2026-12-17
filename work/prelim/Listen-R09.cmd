@echo off
setlocal
chcp 65001 >nul
set "R09_DIR=%~dp0"
set "PS=%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe"
if /i "%~1"=="list" goto list
if not "%~1"=="" exit /b 2
echo 请插入调试线，选择它对应的 USB 串口。请勿选择蓝牙串口。
echo 显示 Listening 后再给小车上电。只接收 120 秒，记录保存在本目录。
"%PS%" -NoLogo -NoProfile -ExecutionPolicy RemoteSigned -Command "$ErrorActionPreference='Stop'; $rx=Join-Path $env:R09_DIR 'board-console.ps1'; & $rx; $port=(Read-Host 'COM port (e.g. COM7), Enter to cancel').Trim().ToUpperInvariant(); if($port){ $file=Join-Path $env:R09_DIR ('uart-'+(Get-Date -Format 'yyyyMMdd-HHmmss')+'.jsonl'); & $rx -Port $port -Seconds 120 -OutputPath $file }"
set "RC=%errorlevel%"
pause
exit /b %RC%
:list
"%PS%" -NoLogo -NoProfile -NonInteractive -ExecutionPolicy RemoteSigned -File "%~dp0board-console.ps1"
exit /b %errorlevel%
