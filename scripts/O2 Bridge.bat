@echo off
rem === 0/2-02 bridge stage - unitree_mujoco in WSL, SAME DDS as the real dog ===
rem
rem   This is the ONLY part of the project that can reach real hardware. It launches through
rem   safe_launch.py, which REFUSES unless: INTERFACE is loopback, DOMAIN_ID is not 0, and the
rem   real dog does not answer a ping. Read sim\bridge\README.md first.
rem
rem   "O2 Bridge.bat"            check isolation, then launch the simulator
rem   "O2 Bridge.bat" --check    check only
rem   "O2 Bridge.bat" listen     read 5s of LowState off DDS (sim must be running)
rem
set PY=/home/billdozer/o2venv/bin/python
set B=/mnt/c/path/to/O2-02/sim/bridge
if "%~1"=="listen" (
  wsl.exe -d Ubuntu-24.04 -- %PY% "%B%/listen.py" --seconds 5
) else (
  wsl.exe -d Ubuntu-24.04 -- %PY% "%B%/safe_launch.py" %*
)
pause
