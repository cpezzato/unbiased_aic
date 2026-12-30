#!/bin/bash
# Full headless demo: (1) paper's 2-DOF MATLAB study in GNU Octave, (2) ROS 1 closed loop
# of the upstream C++ controller node (AIC and u-AIC) on a fake Panda. Ends with
# "[demo] RESULT: PASS|FAIL".
set -u
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
mkdir -p /tmp/out
export OUT_DIR=/tmp/out
RUN_OCTAVE=${RUN_OCTAVE:-1}
RUN_ROS=${RUN_ROS:-1}
pass=1

if [ "$RUN_OCTAVE" = 1 ]; then
  echo "[demo] ---- part 1: Octave 2-DOF simulation (N_SAMPLES=${N_SAMPLES:-20} per Table I row) ----"
  octave-cli --no-gui --quiet /ws/src/unbiased_aic/docker/octave_demo.m 2>&1 | grep --line-buffered -v '^warning: function .* shadows' || true
  [ "$(cat /tmp/out/octave_result.txt 2>/dev/null)" = 1 ] || pass=0
fi

if [ "$RUN_ROS" = 1 ]; then
  echo "[demo] ---- part 2: ROS Noetic controller node on fake Panda (external load step 4 s after controller start, within the u-AIC integrator limit k_i*max_i = 2 Nm) ----"
  for c in aic unbiased_aic; do
    rm -f /tmp/out/ros_$c.txt
    timeout 150 roslaunch unbiased_aic demo.launch controller:=$c 2>&1 \
      | grep --line-buffered -E "\[demo\]|controller active|\] t=|diverged"

  done
  # u-AIC must hold the pose despite the unmodelled load (integral action on unbiased
  # beliefs); AIC result is reported only (its beliefs are biased by the prior).
  r=$(cut -d' ' -f1 /tmp/out/ros_unbiased_aic.txt 2>/dev/null)
  [ "$r" = 1 ] || pass=0
  echo "[demo] ROS check: u-AIC holds pose under load: $([ "$r" = 1 ] && echo yes || echo no);" \
       "AIC: $([ "$(cut -d' ' -f1 /tmp/out/ros_aic.txt 2>/dev/null)" = 1 ] && echo holds || echo 'does not hold (steady-state bias)')"
fi

if [ $pass = 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; exit 1; fi
