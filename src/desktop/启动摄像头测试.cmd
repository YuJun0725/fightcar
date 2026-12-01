@echo off
setlocal
cd /d "%~dp0..\.."
if not exist ".venv-vision\Scripts\python.exe" (
    py -3 -m venv .venv-vision
    if errorlevel 1 goto failed
)
".venv-vision\Scripts\python.exe" -c "import cv2, numpy, tkinter; assert hasattr(cv2.aruco, 'ArucoDetector')" >nul 2>&1
if errorlevel 1 (
    ".venv-vision\Scripts\python.exe" -m pip install --only-binary=:all: -r src\fightcar\vision\requirements.txt
    if errorlevel 1 goto failed
)
".venv-vision\Scripts\python.exe" -X utf8 src\desktop\vision_preview.py %*
if errorlevel 1 goto failed
exit /b 0
:failed
echo Camera preview could not start. See the error above.
pause
exit /b 1
