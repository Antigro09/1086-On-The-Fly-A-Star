@echo off
cd /d "%~dp0"
if "%~1"=="" (
    call Start-Windows.bat --v4 25188
) else (
    call Start-Windows.bat --v4 %1
)
