@echo off
setlocal
cd /d "%~dp0"
set "VENV=.venv-%COMPUTERNAME%"
set "LOG=%~dp0setup_log_%COMPUTERNAME%.txt"
echo Turret setup on %COMPUTERNAME% - %date% %time% > "%LOG%"
echo Setting up Python for the turret software on %COMPUTERNAME%...

set "PY="
py -3 -c "import sys" >nul 2>&1
if not errorlevel 1 set "PY=py -3"
if defined PY goto havepy
python -c "import sys" >nul 2>&1
if not errorlevel 1 set "PY=python"
if defined PY goto havepy
echo FAIL: no working Python found >> "%LOG%"
echo No working Python found. Install Python from python.org, then run this again.
pause
exit /b 1

:havepy
echo Using: %PY% >> "%LOG%"
%PY% -c "import sys; print('PYTHON', sys.version, sys.executable)" >> "%LOG%" 2>&1

if exist "%VENV%\Scripts\python.exe" goto havevenv
echo Creating %VENV% ...
%PY% -m venv "%VENV%" >> "%LOG%" 2>&1
if errorlevel 1 goto fail
:havevenv

echo Installing packages - this can take a few minutes...
"%VENV%\Scripts\python.exe" -m pip install --upgrade pip >> "%LOG%" 2>&1
"%VENV%\Scripts\python.exe" -m pip install --only-binary=:all: -r requirements.lock >> "%LOG%" 2>&1
if errorlevel 1 (
  echo Pinned versions not available for this Python, using requirements.txt >> "%LOG%"
  "%VENV%\Scripts\python.exe" -m pip install --only-binary=:all: -r requirements.txt >> "%LOG%" 2>&1
  if errorlevel 1 goto fail
)

echo Checking...
"%VENV%\Scripts\python.exe" -c "import tkinter, serial, cv2, numpy, PIL; print('CHECK OK', 'tk', tkinter.TkVersion, 'pyserial', serial.VERSION, 'opencv', cv2.__version__, 'numpy', numpy.__version__, 'pillow', PIL.__version__)" >> "%LOG%" 2>&1
if errorlevel 1 goto fail
"%VENV%\Scripts\python.exe" -c "import sys; sys.path.insert(0, '.'); import turret.app, turret.gui; print('APP IMPORT OK')" >> "%LOG%" 2>&1
if errorlevel 1 goto fail
echo SETUP DONE >> "%LOG%"
echo Setup finished OK.
exit /b 0

:fail
echo SETUP FAILED >> "%LOG%"
echo Setup failed - see %LOG%
pause
exit /b 1
