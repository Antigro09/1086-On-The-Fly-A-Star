@echo off
cd /d "%~dp0"
if "%~1"=="" (
    call Start-Windows.bat --stress 15004
) else (
    call Start-Windows.bat --stress %1
)
