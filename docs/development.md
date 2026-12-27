# Omron LD-90x + cart + TM5S mobile manipulator (ROS 2 Jazzy + Gazebo Harmonic)

Phase 1: robot model in RViz and Gazebo with ros2_control (velocity-level interfaces). No controllers/MoveIt/gripper/task world.

## Workspace
- `src/motm_description` – xacro model, `config/platform_params.yaml` (ALL geometry, ESTIMATED), ros2_control tags
- `src/motm_bringup` – `display.launch.py`, `sim.launch.py`, controllers, RViz config, flat-ground world
- `src/tm_description_humble` – sparse checkout of `origin/humble` of TechmanRobotInc/tm2_ros2 (only `tm_description`, has the TM5S)
- `src/tm2_ros2` – `jazzy` clone, every package `COLCON_IGNORE`d (kept for the real-robot driver later)

## Build
    sudo apt install ros-jazzy-velocity-controllers ros-jazzy-ros2controlcli   # once
    cd ~/omron_ws && source /opt/ros/jazzy/setup.bash && colcon build && source install/setup.bash

## RMW note
If your shell exports `RMW_IMPLEMENTATION=rmw_zenoh_cpp` + `ZENOH_CONFIG_OVERRIDE` (real Jackal) and the router is not
reachable, every ROS node dies at start-up. Use your `sim_mode` alias (or `unset RMW_IMPLEMENTATION ZENOH_CONFIG_OVERRIDE`)
before the commands below.

## Run
    ros2 launch motm_bringup display.launch.py              # RViz + joint_state_publisher_gui (arm in ready pose)
    ros2 launch motm_bringup sim.launch.py                  # Gazebo GUI
    ros2 launch motm_bringup sim.launch.py headless:=true   # server only

## Acceptance tests
1. Frames: `ros2 launch motm_bringup display.launch.py`, then `ros2 run tf2_tools view_frames`
   (single tree base_footprint -> base_link -> cart_link -> tm_base -> tm_link_0..6 -> tm_flange -> tcp).
2. `ros2 launch motm_bringup sim.launch.py headless:=true`, then `ros2 control list_controllers`
   (joint_state_broadcaster, diff_drive_controller, arm_velocity_controller all active).
3. `python3 src/motm_bringup/scripts/acceptance_test.py drive`  (TwistStamped 0.3 m/s, 3 s, 50 Hz on /cmd_vel; reads /odom)
   Manual equivalent (header stamp must be non-zero): `ros2 topic pub -r 50 /cmd_vel geometry_msgs/msg/TwistStamped "{header: {stamp: now}, twist: {linear: {x: 0.3}}}"`
4. `python3 src/motm_bringup/scripts/acceptance_test.py arm`
   Manual: `ros2 topic pub -r 50 /arm_velocity_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.2,0,0,0,0,0]}"`
5. `python3 src/motm_bringup/scripts/acceptance_test.py rates`; real-time factor: `gz topic -e -t /stats -n 3`

## Topics
`/cmd_vel` (TwistStamped, remapped from /diff_drive_controller/cmd_vel), `/odom`, `/joint_states`,
`/arm_velocity_controller/commands` (Float64MultiArray), `/clock` (bridged).

## Swapping the arm
`arm_model:=tm5s` (default) selects `macro.<model>-nominal.urdf.xacro` and macro `<model>` of tm_description.

## TODO / estimated parameters / issues
- Every value in `motm_description/config/platform_params.yaml` is ESTIMATED from photos — TODO measure
  (incl. extras: ld_ground_clearance, ld_body_size, ld_mass, caster/leg/conveyor/board masses, board size/pose).
- Arm: TM5S from the `humble` branch. Inertials have zero CoG offsets, base link_0 is a 1 kg placeholder cylinder, total 22.15 kg vs 23.9 kg datasheet.
- TM5S joint position limits in the humble URDF (mostly +-360 deg) to be verified against the TM5S datasheet before controller work (K3 uses joint limits).
- Unprefixed/ROS1 parts of the humble wrapper (macro.gazebo/transmission) are not used; tm_gazebo and tm5s_moveit_config are not used.
- Ready pose `arm_ready_pose` is a placeholder pose found by FK (flange ~0.45 m ahead, 0.2 m above arm base, pointing down).
- Velocity command interfaces in gz_ros2_control are kinematic: effort limits are not enforced.

## Arm colour
`arm_color` xacro arg (default `tm_dark_grey`, rgba 0.25 0.25 0.27, defined in `motm.urdf.xacro`). The URDF material
overrides the colours in the TM5S `.obj/.mtl` meshes in both RViz and Gazebo (verified by rendering), so the arm is a uniform colour.
Upstream `tm5s-j1.obj` references a non-existent `trs5-j1.mtl` (Gazebo logs a warning; harmless because the URDF material is used).

## Gripper (Phase 2 Step 1)
`urdf/gripper.urdf.xacro`: palm box + two prismatic fingers on `tm_flange`; params under `gripper:` in `platform_params.yaml`
(all PLACEHOLDER — own design TBD). Joint value 0 = fingers touching, 0.04 = fully open (0.08 m opening). `tcp` is the fingertip
centre (0.12 m from the flange, 1 cm behind the tips). `gripper_controller` (`position_controllers/JointGroupPositionController`,
topic `/gripper_controller/commands`, `Float64MultiArray [left, right]`).
- Closed-on-cube position 0.016 (cube half-width + 1 mm) so the fingers do not touch the cube; finger collisions stay enabled.
- **Do not step-command the fingers**: with gz_ros2_control's velocity-servo position mode, a large step command (e.g. 0 -> 0.04) overshoots
  into the joint limit, and a joint sitting on a limit then stays stuck. Ramp the command over >= 0.4 s (0.4 s and 1 s ramps tested, including
  to/from the stroke ends). URDF joint limits are the stroke +- `limit_margin` (5 mm) as a safety margin.

## Task world (Phase 2 Step 2)
    ros2 launch motm_bringup sim.launch.py world:=$(ros2 pkg prefix motm_bringup)/share/motm_bringup/worlds/motm_task.sdf [x:=0.0 y:=0.0 yaw:=0.0] [headless:=true]
- Pick table (top 0.40 x 0.40 m, 0.70 m high) at (2.0, -1.0); place table (same size) at (4.0, -1.0) with a shallow tray
  (0.30 x 0.30 outer, 0.03 m walls); cube 0.03 m / 0.05 kg centred on the pick table (centre z = 0.715).
- **Note: the tables are mirrored to y = -1 versus the proposal, because the arm is on the cart's right (-y) side.**
- Robot spawn: launch args `x`, `y`, `yaw` (default 0 0 0).
- Ground truth (Gazebo world frame, not odometry): `/object_pose` (cube) and `/tcp_pose` (tcp link), `geometry_msgs/PoseStamped`,
  frame `world`, 100 Hz, sim-time stamped. Gazebo's PosePublisher plugin -> ros_gz_bridge (`/model/cube/pose`, `/model/motm/pose`, TFMessage)
  -> `motm_task/gt_pose_relay` (composes the robot link poses, which Gazebo gives relative to the model, with the model pose).
  `tcp` is kept as a real Gazebo link via `preserveFixedJoint`.

## MATLAB connection (R2026b <-> Gazebo sim over ROS 2)
**Setup.** `motm_env.sh` (sourced by the sim terminal and by `start_matlab.sh`) sets `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`,
`ROS_DOMAIN_ID=42`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and drops the Jackal Zenoh variables in *that shell only*.
It does not touch `~/.bashrc` or the Zenoh/Jackal setup. Suggested alias for `~/.bashrc` (replaces `sim_mode` for this project):

    alias motm_sim='source /opt/ros/jazzy/setup.bash && source ~/omron_ws/install/setup.bash && source ~/omron_ws/motm_env.sh'

**Run.**

    # terminal 1 (sim)
    motm_sim && ros2 launch motm_bringup sim.launch.py headless:=true      # or without headless:=true for the GUI
    # terminal 2 (MATLAB; any shell, the launcher sets the DDS env itself)
    ~/omron_ws/start_matlab.sh                                             # desktop
    ~/omron_ws/start_matlab.sh -nodisplay -batch "motm_ros_smoke_test"     # smoke test (matlab/motm_ros_smoke_test.m)

The smoke test prints one `/joint_states` and one `/odom`, drives `/cmd_vel` (TwistStamped, stamped with sim time from `/clock`) at 0.1 m/s
for 1 s of sim time, checks `/odom` x increased (~0.097 m) and that the base stops after a zero command.

**Root cause of "MATLAB only sees /parameter_events and /rosout".** MATLAB R2026b bundles ROS 2 **Jazzy** (rclcpp 28.1, Fast DDS 2.14.5,
rmw_fastrtps_cpp; no Zenoh RMW), i.e. the same distro and Fast DDS version as the sim, so there is no wire/version mismatch.
1. Inherited Zenoh env: `RMW_IMPLEMENTATION=rmw_zenoh_cpp` + `ZENOH_CONFIG_OVERRIDE` (Jackal router) -> MATLAB cannot start its ROS 2 node. `motm_env.sh` fixes this.
2. With Fast DDS the setup was already correct (domain 42, with LOCALHOST or without, shared memory or UDP-only all work), but DDS discovery in a *fresh* MATLAB
   process takes ~3-5 s. `ros2 topic list` right after startup (or after a 4 s pause) returns a partial graph: measured 2 / 6 / 7 / 27 / 28 topics on identical
   settings, and 28 stably after ~5 s. Listing topics once in a new session therefore shows only `/parameter_events` and `/rosout`.
   Create a node (or call `ros2 topic list` twice) and wait ~5 s, or just `receive(...)` with a timeout as the smoke test does.

## Grasp mechanism (Phase 2 Step 3) and acceptance tests (Step 4)
`motm_task/grasp_manager` (started by `sim.launch.py` when `task:=true`, default; world name via `world_name:=` default `motm_task`):
- `/gripper/grasp` (std_srvs/Trigger): records the call time and TCP–object error (Gazebo ground truth, nearest object), ramps the fingers closed over
  `gripper_close_time` (0.4 s, never stepped). At the END of the ramp the error is measured again; the object is attached only if
  error <= `grasp_tolerance` (0.01 m). The service returns after that decision with a JSON message (also published on `/grasp_events`).
- `/gripper/release`: detaches at the START of the open ramp, then ramps the fingers open; returns when the ramp has finished.
- `/grasp_events` (std_msgs/String, one JSON object per event): grasp: `event object t_call err_call_mm t_decision err_decision_mm tolerance_mm close_time_s success attached note`;
  release: `event object t_call err_call_mm t_decision err_decision_mm open_time_s t_open_done success detached note` (sim-time seconds; `success` of a grasp is based on the decision-time error).
- Gazebo's DetachableJoint attaches the moment it is created, so the plugin is added to the robot model with `/world/<world>/entity/system/add` only when a grasp
  succeeds (parent link `tm_link_6`: the palm is lumped into it), one plugin per object with topics `/motm/grasp/<object>/{attach,detach,state}`
  (bridged to ROS in `sim.launch.py`). It attaches at the current relative pose (no snapping). Later grasps of the same object publish its attach topic.
  For more objects add them to the `objects`/`object_pose_topics` parameters and add the three bridge entries per object in `sim.launch.py`.
- gz_ros2_control finger servo gain: `gz_ros_control.position_proportional_gain` = 0.05 in `controllers.yaml` (default 0.1 makes step commands overshoot into the joint limits
  and stick; 0.03/0.05 clean, 0.08 not). Still ramp the fingers.

Run the tests (sim in the task world, robot spawned beside the pick table):

    motm_sim
    ros2 launch motm_bringup sim.launch.py headless:=true world:=$(ros2 pkg prefix motm_bringup)/share/motm_bringup/worlds/motm_task.sdf x:=2.0 y:=0.0
    ros2 run motm_task task_tests          # tests 1-5, 7, 6 ; or e.g.  ros2 run motm_task task_tests 3 4
Tests: 1 world/controllers, 2 gripper open/close, 3 static grasp + lift + drive 1 m, 4 place into the tray (drive 1 m more, release),
5 negative (TCP 3 cm off), 7 re-grasp of the same object, 6 `/grasp_events` content. `task_tests` moves the arm with a joint-space P-loop to numerically computed IK
solutions — a test-only helper, not a project controller.

## Controller interface (Phase 3)
See `docs/interface.md` (layout tables generated from `src/motm_task/config/interface_layout.yaml`; regenerate with
`python3 src/motm_task/scripts/gen_interface_layout.py`, which also writes `matlab/motm_interface_layout.m`).
Checks: `ros2 run motm_task interface_selftest`. The TRUE base pose in the world is published on `/base_pose` (used for the robot-relative perception).


## Lockstep sync (Phase 3, Step 2)
    ros2 launch motm_bringup sim.launch.py headless:=true controller_interface:=true world:=<share>/motm_bringup/worlds/motm_task.sdf [lockstep:=false]
    ros2 run motm_task dummy_controller --ros-args -p steps:=500 -p arm_motion:=true      # Python dummy: drives straight at vF, small arm motion
Tests: use the isolated `src/motm_task/scripts/task_run_episode.sh` + `task_compare.py` (own ROS domain/gz partition per run). The old
`lockstep_run_once.sh`/`lockstep_compare.py` scripts were removed (not isolated -> stray sims contaminated results). See `docs/interface.md` for the protocol.


## Task manager (Phase 3, Step 3)
    # episode with the Python dummy (drive straight, arm still): APPROACH -> REACH -> FAIL (passed the object)
    src/motm_task/scripts/task_run_episode.sh pass dummy_controller "-p steps:=100000" ""
    # scripted test controller (IK, robot spawned beside the pick table): REACH -> GRASP -> CARRY -> PLACE -> DONE
    src/motm_task/scripts/task_run_episode.sh pick task_test_controller "" "x:=2.0 y:=0.0"
Both save the `/task/result` JSON to `/tmp/task_<tag>.json` (the control states to `.states`). Parameters: `task_params:=<yaml>` (node `task_manager`, see docs/interface.md).
`task_test_controller` is a test helper, not one of K1-K5. Start the next episode only after the previous sim has exited.

### Determinism and the rejected-grasp test (lockstep)
    OUT=/tmp/task_a.json src/motm_task/scripts/task_run_episode.sh a task_test_controller "" "x:=2.0 y:=0.0"     # (wait for the sim to exit)
    OUT=/tmp/task_b.json src/motm_task/scripts/task_run_episode.sh b task_test_controller "" "x:=2.0 y:=0.0"
    python3 src/motm_task/scripts/task_compare.py /tmp/task_a.json /tmp/task_b.json      # sha256 of every state, events, result: bit-for-bit
    OUT=/tmp/task_j.json src/motm_task/scripts/task_run_episode.sh j task_test_controller "-p offset_x:=0.015" "x:=2.0 y:=0.0"   # rejected grasp -> FAIL
Each episode runs in its own ROS domain and gz partition (`task_run_episode.sh`), so stray simulations cannot interfere.

## Visual demo (3 terminals): on-the-move pick and place
Start in this order. Each terminal first sources `demo_env.sh` (fixed ROS domain 77, gz partition `motm_demo`, Fast DDS, localhost, and NVIDIA PRIME offload for Gazebo and RViz;
add `--no-nvidia` after the script name to keep the default renderer):

    # Terminal 1 - simulation (Gazebo GUI + lockstep + task_manager + stepped_grasp); waits until the controller connects; prints a status line every second
    source ~/omron_ws/src/motm_task/scripts/demo_env.sh && ros2 launch motm_bringup demo_sim.launch.py            # options: vF:=0.2 (0.3 default)  fail:=true
    # Terminal 2 - RViz (robot model, TF, TCP / perceived object / perceived target / phase markers)
    source ~/omron_ws/src/motm_task/scripts/demo_env.sh && ros2 launch motm_bringup demo_rviz.launch.py
    # Terminal 3 - run the episode: starts the scripted test controller, prints the phase changes and, at the end, the /task/result; then exits
    source ~/omron_ws/src/motm_task/scripts/demo_env.sh && ros2 run motm_task demo_run

To run again: Ctrl-C terminal 1 (it cleans up fully), restart terminal 1, then run terminal 3 again (RViz can stay open).
- `fail:=true` gives the rejected-grasp case (the controller aims 15 mm off the cube -> GRASP -> FAIL, the cube stays on the table).
- If the controller (terminal 3) is stopped mid-episode, terminal 1 aborts after 10 s with "CONTROLLER LOST -- restart Terminal 1"; `demo_run` refuses to start (with a clear message)
  when an episode is already running, aborted or finished. Only the FIRST command may take long (600 s).
- Terminal 1 prints `[progress] k=.. t=.. phase=.. ms/step` about once per second and clear `=== EPISODE STARTED / ENDED / ABORTED ===` lines. At the end of an episode the sim stays paused.
- RViz while paused: Terminal 1 also runs `demo_tf_hold` (demo only): while the sim is paused (waiting for the controller, or after the episode) it re-publishes the last `/tf`, so the robot
  model stays visible (not red) even if RViz is started or restarted late. It is passive and stops as soon as the sim runs; `demo_rviz` and `demo_markers` run with `use_sim_time:=true`.
- Leftover processes: `demo_sim.launch.py` refuses to start (and lists them with the cleanup command) if old sim/demo processes (gz sim, lockstep_sync, task_manager, stepped_grasp, controllers, demo_run, ...) are still alive.
- The robot spawns at (0, 0) and drives along y = 0 at constant v = vF for the whole episode; the arm tracks the cube, then the tray, while the base moves. The sim runs in lockstep
  (about 35 ms of wall time per 20 ms step on this machine, i.e. ~0.6x real time headless). `task_test_controller` is a TEST helper, not one of K1-K5.

### Terminal 3 with a Simulink controller (instead of the Python test controller)
Same Terminals 1 and 2; in Terminal 3 start the Simulink harness (MATLAB joins the demo domain 77 through `MOTM_DOMAIN_ID`, which `demo_env.sh` exports; MATLAB takes ~30 s to start):

    source ~/omron_ws/src/motm_task/scripts/demo_env.sh && ros2 run motm_task demo_run_simulink [controller_model]     # default k0_test

It uses the same join / refusal / abort messages as `demo_run`, relays MATLAB's `[simulink] k=.. controller x ms/step` lines, prints the result and the controller timing statistics.
`k0_test` just drives straight and holds the arm, so the episode ends with FAIL (passed the object) - that is expected; it is the harness test controller, not a pick-and-place controller.

## Simulink harness (Phase 3, Step 4)
- `matlab/build_harness.m` generates `matlab/motm_harness.slx` and `matlab/controllers/k0_test.slx` (re-run any time); `matlab/motm_run_episode.m` runs one episode against a running lockstep sim
  (`./start_matlab.sh --domain <N> -batch "motm_run_episode('k0_test');"`, domain N = the sim's `ROS_DOMAIN_ID`; `demo_env.sh` shells already export it).
- One command, isolated end to end (own random ROS domain, headless sim + MATLAB, result + timing files):
  `src/motm_task/scripts/simulink_run_episode.sh <tag> [controller_model] ["vF:=0.2"]`; compare two runs bit for bit with `task_compare.py /tmp/task_<a>.json /tmp/task_<b>.json`.
- Simulink R2026b has no blocking ROS 2 Subscribe block (only "At sample time" / "Immediately on arrival"): the harness reads/writes the lockstep topics with two MATLAB System blocks
  (`+motm/StateReceive.m`, `+motm/CmdSend.m`, interpreted execution, ROS 2 MATLAB API; class `+motm/Link.m`). See `docs/interface.md`, "How to add a controller".
- Deprecated/removed: `lockstep_run_once.sh`, `lockstep_stats_collect.py`, `lockstep_compare.py` (not isolated); use `task_run_episode.sh` / `simulink_run_episode.sh` + `task_compare.py`.

## MATLAB kinematics (Phase 3, Step 5)
- `matlab/export_urdf.sh` regenerates `matlab/motm.urdf` (xacro-expanded, `package://` meshes -> absolute paths); `matlab/motm_robot.m` = `importrobot` (column data format, root `base_footprint`, TCP body `tcp`).
- Check against the Python kinematics (the FK/Jacobian of `motm_task.kinematics` / the test controller): `python3 src/motm_task/scripts/kin_reference.py /tmp/kin_ref.json 20`, then
  `./start_matlab.sh -batch "motm_kin_check('/tmp/kin_ref.json');"` (ready pose + 20 random configurations within the joint limits).

## Simulink controllers (Phase 3 Step 6 + Phase 4)
`docs/controllers.md`: `k_ref` = REFERENCE/TEMPLATE controller (not one of the compared methods), K1 decoupled PID, K2 whole-body pseudo-inverse, K3 reactive QP, K4 LTV MPC, K5 kinematic sliding mode
(first versions). Parameters in `matlab/controllers/params/*.m`. Demo: `ros2 run motm_task demo_run_simulink k_ref` (or `k1_pid` ... `k5_smc`).
Evaluation: `src/motm_task/scripts/phase4_eval.sh` -> `progress_report/data/phase4_first_eval.csv`.

## Presentation assets (Step D)
`progress_report/index.md` lists the videos (Gazebo camera sensors, headless), Simulink figures, plots and the architecture figure. Cameras: `worlds/motm_task_video.sdf` + `sim.launch.py video_cams:=true`;
`src/motm_task/scripts/video_run_episode.sh` (record), `video_make_all.sh` (overlays + ffmpeg); plots `matlab/report/`.
