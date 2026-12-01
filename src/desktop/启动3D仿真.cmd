@echo off
setlocal
cd /d "%~dp0..\.."
set "PYTHONPATH=%CD%\src"
set "PYTHONUTF8=1"
if not exist ".venv-sim\Scripts\python.exe" (
  echo Creating local simulation environment...
  py -3 -m venv .venv-sim
  if errorlevel 1 goto failed
)
.venv-sim\Scripts\python.exe -c "import panda3d, cv2, numpy" >nul 2>&1
if errorlevel 1 (
  .venv-sim\Scripts\python.exe -m pip install -r src\simulation\requirements.txt
  if errorlevel 1 goto failed
)
.venv-sim\Scripts\python.exe -m simulation %*
if "%errorlevel%"=="130" exit /b 0
if errorlevel 1 goto failed
exit /b 0
:failed
echo Simulation stopped with an error or safety stop. See the message above.
pause
exit /b 1
