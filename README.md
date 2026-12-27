# Mobile manipulation on the move (Omron LD-90x + cart + TM5S)

Simulation of pick-and-place while the mobile base keeps moving. The platform is an Omron LD-90x base with a cart carrying a
Techman TM5S arm. Five controllers (K1 decoupled PID, K2 whole-body pseudo-inverse, K3 reactive QP, K4 LTV MPC, K5 kinematic
sliding mode) are written in MATLAB/Simulink and run in lockstep with Gazebo over ROS 2.

**Status:** the controllers are first, untuned versions, evaluated in simulation only.

## Requirements
- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic
- MATLAB R2026b with ROS Toolbox, Simulink, Robotics System Toolbox, Optimization Toolbox, MPC Toolbox
- Build tools: `sudo apt install git python3-vcstool python3-rosdep python3-colcon-common-extensions`,
  then `sudo rosdep init` once (skip if already initialised). The other ROS and Python dependencies are installed by `rosdep` below.
- Optional, only for the plot and video scripts: `sudo apt install python3-matplotlib python3-opencv python3-pil ffmpeg`

## Get and build
The scripts expect the workspace at `~/omron_ws`.

    git clone https://github.com/erdembahadir/mobile-manip-otm.git ~/omron_ws
    cd ~/omron_ws
    vcs import src < omron_ws.repos
    git -C src/tm_description_humble sparse-checkout set tm_description   # only the TM5S description
    touch src/tm2_ros2/COLCON_IGNORE                                      # kept for the real-robot driver, not built
    source /opt/ros/jazzy/setup.bash
    rosdep update
    rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy   # may ask for sudo
    colcon build
    matlab/export_urdf.sh                                                 # writes matlab/motm.urdf

## Run the demo (three terminals, in this order)
Each terminal sources `demo_env.sh`, which sets ROS_DOMAIN_ID=77, Gazebo partition `motm_demo`, Fast DDS with localhost-only
discovery, and NVIDIA PRIME offload (add `--no-nvidia` after the script name to disable it).

    # 1: simulation (Gazebo, lockstep, task manager); options: vF:=0.2 (default 0.3), fail:=true
    source ~/omron_ws/src/motm_task/scripts/demo_env.sh && ros2 launch motm_bringup demo_sim.launch.py
    # 2: RViz
    source ~/omron_ws/src/motm_task/scripts/demo_env.sh && ros2 launch motm_bringup demo_rviz.launch.py
    # 3: controller in Simulink: k_ref (reference), k1_pid, k2_pinv, k3_qp, k4_mpc, k5_smc
    source ~/omron_ws/src/motm_task/scripts/demo_env.sh && ros2 run motm_task demo_run_simulink k3_qp

`ros2 run motm_task demo_run` in terminal 3 runs the scripted Python test controller instead (no MATLAB needed).
`start_matlab.sh` looks for MATLAB in `~/MATLAB/R2026b`; override with `MATLAB_BIN`. To repeat, restart terminal 1.

## Folders
| Path | Content |
|---|---|
| `src/motm_description` | robot model (xacro); geometry values are estimates |
| `src/motm_bringup` | launch files, controller config, worlds, RViz |
| `src/motm_task` | lockstep, task manager, grasp logic, evaluation scripts |
| `matlab/` | Simulink harness, controllers K1–K5, parameters |
| `docs/` | [controller interface](docs/interface.md), [controllers](docs/controllers.md), [development notes](docs/development.md) |
| `progress_report/` | figures, videos, run data |

## Not in repo
Upstream Techman packages (see `omron_ws.repos`), build outputs, `matlab/motm.urdf` (generated), raw screen recordings,
raw run logs, and the team project proposal. The progress report and lab photos are not included yet.

## License
Copyright 2026 Erdem Bahadır

The code in this repository is licensed under the [Apache License 2.0](LICENSE). The Techman TM description is not part of
this repository: it is fetched separately via `omron_ws.repos` and keeps its own license.
