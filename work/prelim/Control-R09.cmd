@echo off
setlocal
chcp 65001 >nul
echo R 回车  立即跑一轮    M 回车  以后开机待机    B 回车  以后开机自动跑
echo S 查看状态    G 读取日志    L 原地看球    P 查询舵机    Q 退出并恢复网络
echo V 查看程序版本    U 安装本机发布的新版本，不启动车辆
echo 请先布场。R 会让小车移动。每轮结束后才能发下一条指令。
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoLogo -NoProfile -ExecutionPolicy RemoteSigned -File "%~dp0Wifi-R09.ps1" -Action panel -Connect
if errorlevel 1 pause
