@echo off
cd /d "%~dp0"
if "%~1"=="" (
    call Start-Windows.bat --v5 27051
) else (
    call Start-Windows.bat --v5 %1
)
