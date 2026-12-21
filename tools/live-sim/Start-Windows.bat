@echo off
setlocal
cd /d "%~dp0"
set "PATH=%CD%\win;%PATH%"
set "JAVA=java"
if exist "%JAVA_HOME%\bin\java.exe" set "JAVA=%JAVA_HOME%\bin\java.exe"
if exist "%PUBLIC%\wpilib\2026\jdk\bin\java.exe" set "JAVA=%PUBLIC%\wpilib\2026\jdk\bin\java.exe"
"%JAVA%" -Djava.library.path=win -cp "lib\*" frc.robot.kitbot.LiveSim %*
if errorlevel 1 pause
