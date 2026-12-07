@echo off
setlocal
pushd "%~dp0.."
if errorlevel 1 exit /b 1
if not defined MOTIONARM_VISION_PYTHON set "MOTIONARM_VISION_PYTHON=%CD%\data\vision\.venv\Scripts\python.exe"
if not exist "%MOTIONARM_VISION_PYTHON%" goto missing
"%MOTIONARM_VISION_PYTHON%" -X utf8 "vision\linked_gesture.py" %*
set "launchResult=%errorlevel%"
if not "%launchResult%"=="0" pause
popd
exit /b %launchResult%
:missing
echo Set MOTIONARM_VISION_PYTHON to your inference environment python.exe.
echo See vision\README.md. Keep inference dependencies separate from the backend.
popd
pause
exit /b 1
