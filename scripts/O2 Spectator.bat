@echo off
rem === 0/2-02 physics twin - the spectator window ===
rem Double-click = watch him WALK, camera tracking him (drag orbits, wheel zooms - relative to him).
rem
rem   "O2 Spectator.bat"            walk, tracked camera, 10 minutes
rem   "O2 Spectator.bat" avoid      steer around a wall to the marker (rung 5); "avoid rays"; "avoid \"U trap (no map)\""
rem   "O2 Spectator.bat" obstacle   walk at a wall with the obstacle governor on (ground truth); "obstacle rays" uses LiDAR ray casts
rem   "O2 Spectator.bat" obstacle "box on route"   ...other scenarios: "wall beside", "gap 1.0 m", "leader behind wall"
rem   "O2 Spectator.bat" patrol     patrol the triangle route on a loop until you close it; patrol corridor / patrol "room square"
rem   "O2 Spectator.bat" follow     follow a leader around a square, feed-forward on (until you close it)
rem   "O2 Spectator.bat" follow "square 0.25"   ...other scenarios (quote multi-word names): "L-turn left", stop-and-go, "leader too fast"
rem   "O2 Spectator.bat" tour       approach-and-park on a loop: park, dwell, next marker - until you close it
rem   "O2 Spectator.bat" park       approach-and-park: one target, holds until you close it
rem   "O2 Spectator.bat" park 1.0 -1.0    ...to a target you choose (x fwd, y left, metres)
rem   "O2 Spectator.bat" stand      the stand-and-hold stage
rem   "O2 Spectator.bat" --check    headless stand acceptance test
rem
rem SAFETY: no DDS and no network in either stage. It cannot reach the real dog.
rem The bridge stage is a different launcher ("O2 Bridge.bat") with its own guard.
cd /d "%~dp0..\sim"
set UV=uv
if "%~1"=="" (
  %UV% run --with "mujoco<3.12" --with numpy python o2_gait.py --walk --view --seconds 600 --vx 0.408
) else if "%~1"=="avoid" (
  if "%~2"=="rays" (
    %UV% run --with "mujoco<3.12" --with numpy python o2_avoid.py --scenario "wall with a way round" --rays --view
  ) else if "%~2"=="" (
    %UV% run --with "mujoco<3.12" --with numpy python o2_avoid.py --scenario "wall with a way round" --view
  ) else (
    %UV% run --with "mujoco<3.12" --with numpy python o2_avoid.py --scenario "%~2" --view
  )
) else if "%~1"=="obstacle" (
  if "%~2"=="rays" (
    %UV% run --with "mujoco<3.12" --with numpy python o2_obstacle.py --scenario "wall ahead" --rays --view
  ) else if "%~2"=="" (
    %UV% run --with "mujoco<3.12" --with numpy python o2_obstacle.py --scenario "wall ahead" --view
  ) else (
    %UV% run --with "mujoco<3.12" --with numpy python o2_obstacle.py --scenario "%~2" --view
  )
) else if "%~1"=="patrol" (
  if "%~2"=="" (
    %UV% run --with "mujoco<3.12" --with numpy python o2_patrol.py --route triangle --view --loops 1000
  ) else (
    %UV% run --with "mujoco<3.12" --with numpy python o2_patrol.py --route "%~2" --view --loops 1000
  )
) else if "%~1"=="follow" (
  if "%~2"=="" (
    %UV% run --with "mujoco<3.12" --with numpy python o2_follow.py --scenario "square 0.15" --view --seconds 86400
  ) else (
    %UV% run --with "mujoco<3.12" --with numpy python o2_follow.py --scenario "%~2" --view --seconds 86400
  )
) else if "%~1"=="tour" (
  %UV% run --with "mujoco<3.12" --with numpy python o2_nav.py --tour --view --seconds 86400
) else if "%~1"=="park" (
  if "%~2"=="" (
    %UV% run --with "mujoco<3.12" --with numpy python o2_nav.py --target 1.5 0.5 --view --seconds 3600
  ) else (
    %UV% run --with "mujoco<3.12" --with numpy python o2_nav.py --target %2 %3 --view --seconds 3600
  )
) else if "%~1"=="stand" (
  %UV% run --with "mujoco<3.12" --with numpy python o2_mujoco.py --view
) else (
  %UV% run --with "mujoco<3.12" --with numpy python o2_mujoco.py %*
)
pause
