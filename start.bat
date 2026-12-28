@echo off
rem Double-click to open the project in the browser. The first time it also installs what is needed.
setlocal
cd /d "%~dp0"
title FPV Racer
if exist ".venv\Scripts\python.exe" goto check

echo.
echo   First start: preparing the program. This takes a minute or two and needs internet.
echo.
set "PY="
py -3.12 --version >nul 2>&1 && set "PY=py -3.12"
if not defined PY python -c "import sys; sys.exit(sys.version_info < (3, 11))" >nul 2>&1 && set "PY=python"
if not defined PY (
  echo   Python 3.12 is missing. Install it from https://www.python.org/downloads/
  echo   In the installer, tick "Add python.exe to PATH". Then double-click start.bat again.
  echo.
  pause
  exit /b 1
)
%PY% -m venv .venv
if errorlevel 1 goto failed

:check
".venv\Scripts\python.exe" -c "import cv2, numpy" >nul 2>&1
if not errorlevel 1 goto open
echo   Installing NumPy and OpenCV...
".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -r requirements.txt
if errorlevel 1 goto failed

:open
start "" ".venv\Scripts\pythonw.exe" "tools\ui.py"
exit /b 0

:failed
echo.
echo   The installation did not finish. Check the internet connection and double-click start.bat again.
echo.
pause
exit /b 1
