@echo off
setlocal
chcp 65001 >nul
title 小车双网
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoLogo -NoProfile -ExecutionPolicy RemoteSigned -File "%~dp0Pico-Panel.ps1" -Mode field
if errorlevel 1 pause
