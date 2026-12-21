@echo off
cd /d "%~dp0"
if "%~1"=="" (
    call Start-Windows.bat --free 25008
) else (
    call Start-Windows.bat --free %1
)
