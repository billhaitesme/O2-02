@echo off
rem === 0/2-02 text console - Track A stub body ===
rem Double-click to talk to him. The dog is NOT involved: this package contains no
rem transport to the real robot at all (see README, "the one rule").
rem
rem   "O2 Console.bat"              talk to him via OMEGA-ARC on 127.0.0.1:8001
rem   "O2 Console.bat" --offline    no runtime needed - canned stand-in mind
rem   "O2 Console.bat" --selftest   run the 16 behaviour checks
rem
rem Needs OMEGA-ARC running for the real mind: NERD\Generational AI\Turning\omega-arc\START-OMEGA-ARC.cmd
cd /d "%~dp0..\src"
uv run python -m o2 %*
pause
