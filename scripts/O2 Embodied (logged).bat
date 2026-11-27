@echo off
rem Same as O2 Embodied.bat, but everything is written to out\embodied.log as well as the
rem screen, so a session that dies leaves evidence behind instead of just vanishing.
setlocal
cd /d "%~dp0.."
if not exist out mkdir out
echo === session start %DATE% %TIME% === >> "out\embodied.log"
cd src
uv run --with "mujoco<3.12" --with numpy --with kokoro-onnx python -X faulthandler -m o2 --twin --watch %* 2>&1
echo === exit code %ERRORLEVEL% at %TIME% === >> "..\out\embodied.log"
echo.
echo ---- this window stays open; exit code %ERRORLEVEL% ----
pause
