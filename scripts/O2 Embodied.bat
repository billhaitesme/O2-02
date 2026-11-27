@echo off
rem === 0/2-02 EMBODIED - the console, but the verbs drive the MuJoCo twin ===
rem Talk to him and WATCH him. Locomotion is still operator-gated: ask him to walk,
rem he asks you, you `/approve req-001`, and the dog in the window actually walks.
rem
rem   "O2 Embodied.bat"              OMEGA-ARC mind + twin + spectator window
rem   "O2 Embodied.bat" --offline    no runtime needed (canned mind), still walks
rem   "O2 Embodied.bat" --no-watch   headless twin (no window)
rem
rem Needs OMEGA-ARC for the real mind: NERD\Generational AI\Turning\omega-arc\START-OMEGA-ARC.cmd
setlocal
set WATCH=--watch
set ARGS=
:parse
if "%~1"=="" goto run
if /I "%~1"=="--no-watch" (set WATCH=) else (set ARGS=%ARGS% %~1)
shift
goto parse
:run
cd /d "%~dp0..\src"
uv run --with "mujoco<3.12" --with numpy --with kokoro-onnx python -m o2 --twin %WATCH% %ARGS%
pause
