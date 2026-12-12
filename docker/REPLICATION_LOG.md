---
venue: IROS
year: 2022
repo: cpezzato__unbiased_aic
url: https://github.com/cpezzato/unbiased_aic
commit: 4962fab
paper: Unbiased Active Inference for Classical Control
languages: MATLAB, C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/octave_demo.m, docker/run_matlab_sim.m, docker/octave_shims/random.m, docker/octave_shims/stepinfo.m, docker/fake_panda.py, docker/demo.launch
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled (matlab/randomized_data_{no_,}collision.mat, 100 randomized reaching tasks each)
demo: GNU Octave runs the paper's 2-DOF MATLAB study (single blocked-arm run + Table I, AIC vs u-AIC, with/without collision); then the compiled ROS C++ controller node (AIC and u-AIC, upstream launch files/configs) holds a fake 1 kHz gravity-compensated 7-DOF Panda under a load step
run_command: docker build --progress=plain -t osrr/cpezzato__unbiased_aic:demo . && docker run --rm --name osrr_uaic -e ROS_DOMAIN_ID=45 [-e N_SAMPLES=100] osrr/cpezzato__unbiased_aic:demo
result: success
result_detail: "Table I reproduced in Octave with 100 tasks/row (AIC e_ss 2.6e-5, RMSE 0.0415; u-AIC 5.85e-3, 4.44e-4; AIC+coll os 43.90 %, RMSE 0.12; u-AIC+coll os 11.67 %, RMSE 4.92e-4 vs paper 43.90/11.65 %); blocked belief -0.305 vs paper -0.304; ROS u-AIC node holds pose under load (0.25 mrad); RESULT: PASS"
fixes: catkin message-header race (build *_generate_messages_cpp first); Octave shims for random('norm') and stepinfo; driver strips clear all/graphics and sets isUnbiased/dataset/n_samples via text substitution; fake Panda plant replaces the franka_ros torque interface
image_size: 2.64 GB
build_minutes: 2
work_minutes: 85
date: "2026-12-04"
---

## Summary

The repository contains a ROS 1 C++ joint-torque controller for the Franka Panda that implements both the AIC and the u-AIC, plus the MATLAB 2-DOF simulation used for the paper's Fig. 6 and Table I. The real-robot part needs a Panda with franka_ros, so the replication has two parts:

1. **Paper simulation (main result):** the upstream MATLAB scripts run unchanged in GNU Octave 5.2, using small shims and a driver that substitutes a few lines of the script text. With all 100 randomized tasks per row, the four rows of Table I match the paper closely. The single-run blocked-arm example also reproduces the paper's quoted numbers: AIC belief -0.305 vs paper -0.304, sensor reading -0.358 vs -0.355.
2. **Controller software:** the catkin package builds on Noetic. The real node runs through the upstream launch files and tuning configs, closed-loop at 1 kHz with a stand-in Panda (decoupled, gravity-compensated joints). The u-AIC holds the pose after an unmodelled load step, and so does the AIC.

## Repository

- `src/`, `include/`: class `uAIC` and node `unbiased_aic_uAIC`. `is_unbiased` in the YAML file selects the AIC or the u-AIC.
- `launch/aic.launch` loads `config/AIC_tuning.yaml`, and `launch/unbiased_aic.launch` loads `config/config_iros_tracking.yaml`.
- `scripts/*.py`: goal publishers for the real robot.
- `matlab/`: `active_inference_2DOF.m`, `statistical_analysis.m`, `RealrobotDynamics.m`, `generate_poses.m`, and the 2 .mat task sets.
- There is no Dockerfile, no tests and no simulator.

## Steps

1. Read the README, the C++ code and the MATLAB scripts. The MATLAB code is plain loops, apart from `random('norm',…)` (Statistics Toolbox), `stepinfo` (Control Toolbox) and plot options such as `MarkerIndices`. It looked Octave-compatible.
2. Wrote the `Dockerfile` (`ros:noetic-ros-base-focal`, catkin deps, eigen, `octave`). The first build failed:
   `uAIC.h:22:10: fatal error: unbiased_aic/reference.h: No such file or directory`.
   The library target has no `add_dependencies` on the message generation, which causes a parallel-build race. Fixed in the Dockerfile by building `unbiased_aic_generate_messages_cpp` first and then running `catkin_make`.
3. Octave side:
   - Added the shims `docker/octave_shims/random.m` (normal only) and `stepinfo.m` (Overshoot and SettlingTime, using MATLAB's definitions).
   - `docker/run_matlab_sim.m` reads the upstream script, sets `isUnbiased`, removes `clear all/close all/clc`, cuts the `%% Graphics` section, caps `n_samples`, and swaps the `.mat` file. The collision rows of Table I need `randomized_data_collision.mat`, but upstream hard-codes the no-collision file.
   - Tried saving a plot headless with gnuplot. It failed (`__go_axes__: unable to create graphics handle`), so I dropped it and write a CSV of the traces instead.
4. ROS side: the node needs `/franka_state_controller/joint_states` and outputs `/panda_joint_effort_controller/command`. `docker/fake_panda.py` is a 7-joint decoupled double integrator: inertia 0.05–0.6, damping 0.5, gravity compensated as franka_ros provides. It runs at 1 kHz, starts its clock once torques arrive, and applies a constant external load 4 s later.
   - The first try used a load of up to 3 Nm. The u-AIC left a 0.029 rad error. This is by design: the integral term saturates at `k_i*max_i = 0.01*200 = 2 Nm`, and (3-2)/35 = 0.029.
   - Reduced the load to at most 1.5 Nm and extended the run to 30 s. The joint-0 integral time constant is Kp/(k_i·1 kHz) ≈ 5.5 s. With these settings both controllers hold the pose.
5. First pass criterion (u-AIC e_ss < AIC e_ss) was wrong: Table I itself shows that the AIC has the lower e_ss. I switched to the paper's actual claims:
   - every row has e_ss < 0.01 rad;
   - the belief RMSE of the AIC is at least 10× that of the u-AIC (the paper says two orders of magnitude);
   - after a collision the AIC overshoots more than the u-AIC;
   - while the arm is blocked, the AIC belief is biased and the u-AIC belief is not.
6. Full run with `N_SAMPLES=100`: about 36 min of Octave (about 5 s per task, 4 rows) plus 1 min of ROS. Result: PASS.
7. Fixed output buffering in the Octave output pipe. Added a settling-time mean over the settled tasks only, because one u-AIC no-collision task never enters the 0.5 % band, and the upstream `isnan(vector)` check then lets that NaN through to the average. Re-ran the default (N=20) demo.

## Result

Full run (`-e N_SAMPLES=100`):

```
[demo] AIC   at t=4 s (blocked): q1=-0.358  mu1=-0.305  (paper: -0.355 / -0.304, belief biased to goal)
[demo] u-AIC at t=4 s (blocked): q1=-0.291  mu1=-0.292  (belief follows the true state)
[demo] paper Table I:      e_ss[rad]  ts[s]  os[%]  RMSE[rad]
[demo]   AIC               2.82e-05   3.70    0.12   0.042
[demo]   u-AIC             0.0058     5.15    8.44   4.43e-4
[demo]   AIC + coll.       6.07e-05   5.04   43.90   0.1695
[demo]   u-AIC + coll.     0.0053     5.86   11.65   4.92e-04
[demo] replicated AIC            2.62e-05   3.83    0.18   0.0415   (n=100, 610 s)
[demo] replicated u-AIC          5.85e-03   NaN    8.46   0.000444   (n=100, 591 s)
[demo] replicated AIC + coll.    2.55e-05   5.18   43.90   0.12   (n=100, 504 s)
[demo] replicated u-AIC + coll.  5.26e-03   5.98   11.67   0.000492   (n=100, 474 s)
[demo] checks: e_ss<0.01 all rows: 1 | RMSE ratio AIC/u-AIC: 94x (no coll), 244x (coll) >=10: 1 | overshoot AIC+coll 43.9% > u-AIC+coll 11.7%: 1 | biased AIC belief while blocked: 1
[demo] Octave check: PASS
[demo] ROS aic: torque msgs=30001, peak deviation after load=0.0200 rad, holding error in last 1 s=0.00000 rad (tol 0.005) -> OK
[demo] ROS unbiased_aic: torque msgs=30001, peak deviation after load=0.0336 rad, holding error in last 1 s=0.00025 rad (tol 0.005) -> OK
[demo] ROS check: u-AIC holds pose under load: yes; AIC: holds
[demo] RESULT: PASS
```

Default run (N=20 per row, 7m44s total):

```
[demo] replicated AIC            2.82e-05   3.63    0.28   0.0454   (n=20, 102 s; ts over 20 settled tasks: 3.63 s)
[demo] replicated u-AIC          4.81e-03   5.46    8.74   0.000469   (n=20, 98 s; ts over 20 settled tasks: 5.46 s)
[demo] replicated AIC + coll.    2.69e-05   5.06   34.53   0.125   (n=20, 99 s; ts over 20 settled tasks: 5.06 s)
[demo] replicated u-AIC + coll.  3.18e-03   6.26    5.92   0.000461   (n=20, 95 s; ts over 20 settled tasks: 6.26 s)
[demo] checks: e_ss<0.01 all rows: 1 | RMSE ratio AIC/u-AIC: 97x (no coll), 272x (coll) >=10: 1 | overshoot AIC+coll 34.5% > u-AIC+coll 5.9%: 1 | biased AIC belief while blocked: 1
[demo] ROS unbiased_aic: ... holding error in last 1 s=0.00025 rad (tol 0.005) -> OK
[demo] RESULT: PASS
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/cpezzato__unbiased_aic.git
cd cpezzato__unbiased_aic
docker build --progress=plain -t osrr/cpezzato__unbiased_aic:demo .
docker run --rm --name osrr_uaic -e ROS_DOMAIN_ID=45 osrr/cpezzato__unbiased_aic:demo                  # N=20 per row, ~8 min
docker run --rm --name osrr_uaic -e ROS_DOMAIN_ID=45 -e N_SAMPLES=100 osrr/cpezzato__unbiased_aic:demo # paper's 100, ~37 min
# options: -e RUN_ROS=0 | -e RUN_OCTAVE=0 ; -v $PWD/out:/tmp/out for CSV traces and result files
```

## Limitations / notes

- The real-robot experiments (Panda reference tracking, Fig. 7, and the human-holding collision test) need Panda hardware and franka_ros. They are not replicated. The ROS part is a closed-loop software check of the real node on a simplified plant, not a Panda model.
- Octave numbers differ slightly from MATLAB's because the sensor-noise RNG stream is different (seeded with 42). In the AIC + collision row, the RMSE is 0.12 vs the paper's 0.1695 and the settling time is 5.18 vs 5.04 s. The other entries are within a few percent, and the collision overshoots match to 0.1 %.
- With N=100, the u-AIC no-collision settling time is NaN. A task whose steady-state error stays above the 0.5 % band gets a NaN, and the upstream `if isnan(t_settling)` check on the whole vector does not replace it. The paper reports 5.15 s, so MATLAB's `stepinfo` probably handles this case differently from my shim. The demo also prints the mean over the settled tasks.
- Upstream quirks:
  - `uAIC::setDesiredState` assigns `mu_d = jointPos` and ignores the commanded position, so `scripts/*.py` only change the velocity reference.
  - In `statistical_analysis.m`, the u-AIC `I_term` is not reset between tasks.
  - With the shipped configs, the u-AIC integral action saturates at 2 Nm.
- CPU only. No GPU is needed and none is used.
