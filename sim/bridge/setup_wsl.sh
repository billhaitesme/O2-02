#!/usr/bin/env bash
# Bridge stage setup - cyclonedds + Unitree SDK in WSL, WITHOUT sudo.
#
# Two hard-won rules baked in here:
#
#  1. Run this as a FILE. Inline `wsl.exe -- bash -lc '...'` loses variable assignments across
#     the Windows->WSL boundary (`A=hello; echo $A` prints empty), which silently turned
#     CMAKE_INSTALL_PREFIX=$HOME/... into the unwritable /cyclonedds/install while still
#     exiting 0. It also mangles multi-word output, which made a toolchain probe report "OK"
#     for a cmake that was not installed.
#  2. No sudo. `sudo` needs a password on this box and that is not mine to handle. cmake comes
#     from pip into the venv instead of apt. A compiler cannot come from pip - if gcc/g++/make
#     are missing, that IS an apt job and the script says so and stops.
#
#   wsl.exe -d Ubuntu-24.04 -- bash "/mnt/c/.../sim/bridge/setup_wsl.sh"
set -euo pipefail

ROOT="/home/billdozer"
CYC="$ROOT/cyclonedds"
VENV="$ROOT/o2venv"
export CYCLONEDDS_HOME="$CYC/install"

echo "== 0/6 toolchain =="
MISSING=""
for t in gcc g++ make git python3; do
  if command -v "$t" >/dev/null 2>&1; then
    echo "   $t OK"
  else
    echo "   $t MISSING"
    MISSING="$MISSING $t"
  fi
done
if [ -n "$MISSING" ]; then
  echo
  echo "STOP: these need apt and therefore your password:$MISSING"
  echo "  sudo apt update && sudo apt install -y build-essential git python3-venv"
  exit 2
fi

echo "== 1/6 venv (built first, so it can supply cmake) =="
[ -x "$VENV/bin/python" ] || python3 -m venv "$VENV"
# shellcheck disable=SC1091
source "$VENV/bin/activate"
python -m pip install --upgrade pip wheel setuptools >/dev/null
echo "   $(python --version)"

if command -v cmake >/dev/null 2>&1; then
  echo "   system cmake: $(cmake --version | head -1)"
else
  echo "   no system cmake - installing one from pip (userspace, no sudo)"
  pip install cmake >/dev/null
  echo "   pip cmake: $(cmake --version | head -1)"
fi

echo "== 2/6 cyclonedds =="
if [ ! -f "$CYCLONEDDS_HOME/lib/libddsc.so" ]; then
  rm -rf "$CYC"
  git clone -q --depth 1 -b releases/0.10.x https://github.com/eclipse-cyclonedds/cyclonedds.git "$CYC"
  mkdir -p "$CYC/build"
  cd "$CYC/build"
  cmake .. -DCMAKE_INSTALL_PREFIX="$CYCLONEDDS_HOME" -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF >/dev/null
  cmake --build . --target install --parallel "$(nproc)" >/dev/null
else
  echo "   already built"
fi
test -f "$CYCLONEDDS_HOME/lib/libddsc.so" || { echo "FATAL: libddsc.so missing after build"; exit 1; }
echo "   libddsc.so present"

echo "== 3/6 cyclonedds python =="
python -c "import cyclonedds" 2>/dev/null || pip install "cyclonedds<0.11"
python -c "import cyclonedds; print('   cyclonedds python OK')"

echo "== 4/6 mujoco + unitree sdk =="
pip install mujoco numpy >/dev/null
cd "$ROOT/unitree_sdk2_python" && pip install -e . >/dev/null
python -c "import unitree_sdk2py, mujoco; print('   unitree_sdk2py OK, mujoco', mujoco.__version__)"

echo "== 5/6 isolation config =="
CFG="$ROOT/unitree_mujoco/simulate_python/config.py"
sed -i 's/^DOMAIN_ID *=.*/DOMAIN_ID = 1 # sim only; the real robot defaults to 0/' "$CFG"
sed -i 's/^INTERFACE *=.*/INTERFACE = "lo" # loopback ONLY - a real NIC could reach the dog/' "$CFG"
sed -i 's/^USE_JOYSTICK *=.*/USE_JOYSTICK = 0 # no gamepad attached/' "$CFG"
grep -E '^(ROBOT|DOMAIN_ID|INTERFACE|USE_JOYSTICK) ' "$CFG" | sed 's/^/   /'

echo "== 6/6 unitree_mujoco PD fix (live qpos/qvel, not one-step-stale sensordata) =="
# Stock unitree_mujoco computes its motor PD from sensordata (pre-integration state), which lags
# the live joint state by one step; the stale kd*dq inverts a trot and walks the dog BACKWARD.
# See patches/fix_pd_live_state.py for the full write-up. Idempotent; safe to re-run.
HERE="$(cd "$(dirname "$0")" && pwd)"
python "$HERE/patches/fix_pd_live_state.py" | sed 's/^/   /'

echo
echo "BRIDGE_SETUP_COMPLETE"
