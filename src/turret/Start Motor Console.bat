@echo off
cd /d "%~dp0"
set "PYEXE=.venv\Scripts\python.exe"
if exist ".venv-%COMPUTERNAME%\Scripts\python.exe" set "PYEXE=.venv-%COMPUTERNAME%\Scripts\python.exe"
"%PYEXE%" motor_console.py
if errorlevel 1 pause
