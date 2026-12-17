@echo off
setlocal
chcp 65001 >nul
echo 连接后立即跑一轮，请远离车和机械臂。连接失败不会自动重发启动指令。
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoLogo -NoProfile -NonInteractive -ExecutionPolicy RemoteSigned -File "%~dp0Wifi-R09.ps1" -Action run-now -Connect
set "RC=%errorlevel%"
pause
exit /b %RC%
