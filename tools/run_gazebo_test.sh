#!/usr/bin/env bash
# One-shot Gazebo load test on Ubuntu with Gazebo (Harmonic/Garden: `gz`, Fortress: `ign`) and optionally ROS 2.
# Run from the repository root:   bash tools/run_gazebo_test.sh
# Everything to share is collected in gazebo_test_report.txt.
set -u
REPORT=gazebo_test_report.txt
{
  echo "== heritagegen Gazebo load test, $(date)"
  echo "== system";  uname -a; (lsb_release -ds 2>/dev/null || cat /etc/os-release | head -2)
  echo "== gazebo";  (gz sim --versions 2>/dev/null || ign gazebo --versions 2>/dev/null || echo "gazebo not found")
  echo "== ros";     echo "ROS_DISTRO=${ROS_DISTRO:-not sourced}"
  echo "== python";  python3 --version
} > "$REPORT" 2>&1

if [ ! -d .venv ]; then python3 -m venv .venv --system-site-packages; fi
source .venv/bin/activate
pip install -q --upgrade -e . >> "$REPORT" 2>&1 || { echo "pip install failed, see $REPORT"; exit 1; }

echo "== build" >> "$REPORT"
heritagegen build ahsan_manzil --out build/ahsan >> "$REPORT" 2>&1 || { echo "build failed, see $REPORT" | tee -a "$REPORT"; exit 1; }

for V in "" "_ramp"; do
  echo "== gazebo load test, variant '${V:-_steps}'" | tee -a "$REPORT"
  python3 tools/gazebo_loadtest.py ahsan_manzil build/ahsan --variant "$V" 2>&1 | tee -a "$REPORT"
  cp build/ahsan/gazebo_loadtest/results.txt "build/ahsan/gazebo_loadtest/results${V:-_steps}.txt" 2>/dev/null
  echo "== last 40 lines of the Gazebo server log" >> "$REPORT"
  tail -n 40 build/ahsan/gazebo_loadtest/gazebo_server.log >> "$REPORT" 2>/dev/null
done
echo "Done. Please share $REPORT"
