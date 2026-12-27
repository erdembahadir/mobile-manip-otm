# Controller interface (v1)

One page. The layout tables below are GENERATED from `src/motm_task/config/interface_layout.yaml`
(`python3 src/motm_task/scripts/gen_interface_layout.py` also writes `matlab/motm_interface_layout.m`); do not edit them by hand.
Everything except the controller (Gazebo, task state machine, grasp manager, metrics) is identical for K1-K5.

## Topics
| topic | type | direction | rate |
|---|---|---|---|
| `/motm/control_state` | `std_msgs/Float64MultiArray` (31 elements) | ROS -> controller | one message per control step (lockstep) or 50 Hz (free running) |
| `/motm/control_cmd` | `std_msgs/Float64MultiArray` (10 elements) | controller -> ROS | one message per state, echoing `k` |

Layout version check: both vectors start with `version`; a controller must refuse a state with another version.
`k` is the control-step index; in lockstep mode simulation advances by exactly one control period (default 0.02 s) per step,
and a command whose `k` does not match the current state's `k` is rejected. A state may be re-sent (if no command arrived for 2 s wall,
e.g. a late-joining subscriber or a lost reply): a controller must answer EVERY state it receives, echoing its `k`; extra replies are ignored.

## Frame conventions
- Axes: x forward, y left, z up; angles in rad about +z, wrapped to (-pi, pi]. `odom` is the diff-drive odometry frame (its origin is
  the robot's start pose); `base` = `base_footprint` (floor point midway between the drive wheels, x forward).
- `base_x, base_y, base_theta`: pose of `base_footprint` in `odom` (the controller's own odometry estimate; it drifts).
  `base_v, base_omega`: measured twist in the base frame. `q`, `qd`: TM5S joint positions / velocities (`tm_joint_1..6`).
- **Object and target poses are given in `odom`, as a robot-relative measurement**, mimicking a robot-mounted sensor:

      p_odom = T_odom_base(odometry estimate) * T_base_world(ground truth) * p_world

  `T_base_world` is the inverse of the TRUE base pose in the world (Gazebo ground truth); `p_world` is the ground-truth pose of the
  object (or of the drop pose above the tray). The measurement is taken relative to the true base and then expressed through the
  odometry estimate, so odometry drift shifts the perceived object exactly as it would on a real robot.
- Perception hooks (implemented in `motm_task/perception.py`): `perception_rate_hz` (default **30 Hz**: the object/target measurement is sampled at that rate
  and held between samples, driven by the sim time so it is deterministic in lockstep; 0 = measure at every step, a debug option),
  `perception_noise_pos_std` [m] and `perception_noise_yaw_std` [rad] (seeded Gaussian on the robot-relative measurement, default 0),
  `perception_delay_s` (a measurement sampled at t is delivered at t + delay, default 0) and `perception_delay_steps` (extra whole control steps of
  delay, default 0; test T4). The noise models themselves come later.

## Semantics
- `vF` is set by the task state machine (default 0.3 m/s, 0 after DONE/FAIL). Controllers write it unchanged into cmd `v`
  unless the experiment deliberately overrides it.
- The base command `v, omega` is sent as `/cmd_vel` (TwistStamped); `qd1..qd6` go to `/arm_velocity_controller/commands`.
  The ROS side clamps to the configured velocity limits and counts every clamp (a metric, never silent).

## Lockstep (`lockstep_sync`)
`ros2 launch motm_bringup sim.launch.py controller_interface:=true [lockstep:=true] [control_period:=0.02] ...` starts `motm_task/lockstep_sync`.
With `lockstep:=true` (default) Gazebo starts paused and everything is deterministic:
1. **Bring-up** (no wall-clock dependence): the node waits for the controller manager, loads/configures the four controllers and activates them with one
   `switch_controller` call that takes effect in ONE explicit step; then `settle_time` (2 s) is stepped. The episode starts at sim time 2.02 s (`t` in the state is
   the time since then). The usual spawner chain is not started in this mode. `/odom` is published at 100 Hz here (every controller update) instead of 50 Hz.
2. **Every step k**: publish state k -> wait for a command with `k` (stale ones are counted and dropped) -> clamp and apply it (`/cmd_vel`, `/arm_velocity_controller/commands`)
   -> step Gazebo exactly `control_period` (20 physics steps of 1 ms) -> wait until joint_states, odom and the ground-truth poses carry the new sim time ->
   state k+1. The controller therefore sees the measurements of the last controller update (100 Hz) at or before the new sim time (<= 10 ms old, deterministic).
   `base_v`/`base_omega` come from the wheel joint velocities (the odom twist depends on the controller manager's jittery update period and is not reproducible).
3. Parameters: `cmd_delay_steps`, `perception_delay_steps` (T4), `wait_timeout` (wall s, default 30: on timeout the episode is aborted and logged), `max_steps`
   (tests), joint/base clamp limits (`joint_vel_limits`, `base_v_max`, `base_omega_max`). Every clamp is logged (`CLAMP k=...`) and counted. `/lockstep/stats` (JSON, every 100
   steps and at the end) has steps, clamps, stale/bad commands, wall time per step, the final state and ground truth.
With `lockstep:=false` Gazebo runs freely; the state is published at 50 Hz on sim time and commands are forwarded as they arrive (the usual spawners are used).

## Task manager (`task_manager`, `task_manager:=true`)
One decision per state k (answered on `/task/status` = [k, phase, target xyz yaw in the WORLD frame, vF, gripper_state]; `lockstep_sync` waits for it and puts the
answer into state k+1 -- the phase therefore lags the measurement that caused it by one control step). Episode time = the state's `t` (0 at the first state).

| phase | id | leaves when |
|---|---|---|
| IDLE | 0 | first state -> APPROACH |
| APPROACH | 1 | arm base -> target (perceived object) horizontal distance < `reach_radius` (1.0 m, TODO) -> REACH |
| REACH | 2 | TCP-object distance < `grasp_trigger` (0.02 m) -> GRASP (`/gripper/grasp` is called ASYNCHRONOUSLY; the episode keeps stepping) |
| GRASP | 3 | grasp success -> CARRY, failure -> FAIL (one attempt per pass) |
| CARRY | 4 | TCP within `place_tol_xy` (0.05 m) horizontally and `place_tol_z` (0.05 m) vertically of the drop pose (tray centre, `release_height` 0.05 m above the tray floor) -> PLACE (`/gripper/release` async) |
| PLACE | 5 | `place_settle_time` (0.5 s) after the fingers are open: cube (ground truth) inside the tray and settled -> DONE, else FAIL |
| DONE / FAIL | 6 / 7 | terminal; vF = 0 |
FAIL also when the object is behind the arm base by more than `pass_margin` (0.5 m, TODO) without a grasp, and at `episode_timeout` (60 s). The TCP is computed by forward kinematics
from the state's `q` and odom pose (same URDF as TF; avoids a wall-clock race in lockstep); the REACH test uses the PERCEIVED object pose from the state; the CARRY -> PLACE test uses the PERCEIVED drop pose, computed by the manager itself with the same perception
pipeline as the object (robot-relative measurement through the odometry, rate/noise/delay hooks, same `perception_*` parameters; a fresh sample is taken when CARRY starts),
independently of the state's target field. Ground truth is used only for decisions that are the referee's: the grasp attach and the cube-in-tray check.
Both referee nodes read ONE message per step, `/motm/task_input` (= the state followed by ground truth and the gripper result, see the generated table below), which keeps them deterministic.
In lockstep the gripper is driven by the stepped grasp manager (`stepped_grasp`): `/task/status` carries a `gripper_cmd` (grasp/release); the manager ramps the fingers over
`gripper_close_time` of EPISODE time, decides at the first step at/after the end of the ramp (ground-truth TCP-object error <= `grasp_tolerance`), attaches/detaches the DetachableJoint
while the sim is paused (confirmed through its state topic) and answers `/gripper/step_ack` = [k, finger command, event, err_mm]; `lockstep_sync` waits for it each step,
publishes the finger command and reports the event in the next task_input. Free running keeps the service-based `grasp_manager`.
`vF` = parameter `vF` (0.3 m/s) in APPROACH..PLACE, 0 otherwise. The target is commanded by the task: when it jumps (object -> drop pose) the perception of it is resampled at once.

`/task/result` (std_msgs/String, one JSON line per episode, transient-local): `success, fail_reason, phase_reached, episode_time_s, phase_times_s{phase: episode time of entry}, grasp{...}, release{...}`
(the last `/grasp_events` entries) and `lockstep{steps, end_k, clamps_total, clamps{name: count}, stale_cmds, bad_cmds, sentinel_lost, state_republished, wall_step_ms_mean/max, aborted, reason}`.

<!-- BEGIN GENERATED (gen_interface_layout.py) -->
### Layout version 1

#### State: ROS -> controller, `/motm/control_state` (`std_msgs/msg/Float64MultiArray`, 31 elements)

| idx (0-based / MATLAB) | name | unit | frame | description |
|---|---|---|---|---|
| 0 / 1 | `version` | - | - | interface layout version (this file's `version`) |
| 1 / 2 | `k` | - | - | control step index, 0,1,2,...; the controller must echo it in cmd |
| 2 / 3 | `t` | s | - | simulation time |
| 3 / 4 | `base_x` | m | odom | base_footprint x in odom (diff-drive odometry estimate) |
| 4 / 5 | `base_y` | m | odom | base_footprint y in odom |
| 5 / 6 | `base_theta` | rad | odom | base_footprint yaw in odom, wrapped to (-pi, pi] |
| 6 / 7 | `base_v` | m/s | base | measured forward speed, from the wheel joint velocities: r/2 (w_l + w_r) |
| 7 / 8 | `base_omega` | rad/s | base | measured yaw rate, from the wheel joint velocities: r/W (w_r - w_l) |
| 8 / 9 | `q1` | rad | joint | tm_joint_1 position |
| 9 / 10 | `q2` | rad | joint | tm_joint_2 position |
| 10 / 11 | `q3` | rad | joint | tm_joint_3 position |
| 11 / 12 | `q4` | rad | joint | tm_joint_4 position |
| 12 / 13 | `q5` | rad | joint | tm_joint_5 position |
| 13 / 14 | `q6` | rad | joint | tm_joint_6 position |
| 14 / 15 | `qd1` | rad/s | joint | tm_joint_1 measured velocity |
| 15 / 16 | `qd2` | rad/s | joint | tm_joint_2 measured velocity |
| 16 / 17 | `qd3` | rad/s | joint | tm_joint_3 measured velocity |
| 17 / 18 | `qd4` | rad/s | joint | tm_joint_4 measured velocity |
| 18 / 19 | `qd5` | rad/s | joint | tm_joint_5 measured velocity |
| 19 / 20 | `qd6` | rad/s | joint | tm_joint_6 measured velocity |
| 20 / 21 | `obj_x` | m | odom | PERCEIVED object centre x (robot-relative measurement expressed in odom) |
| 21 / 22 | `obj_y` | m | odom | perceived object centre y |
| 22 / 23 | `obj_z` | m | odom | perceived object centre z |
| 23 / 24 | `obj_yaw` | rad | odom | perceived object yaw about +z |
| 24 / 25 | `phase` | - | - | task phase id (enums.phase), from the task state machine |
| 25 / 26 | `target_x` | m | odom | current task target x (object while approaching/reaching, drop pose while carrying) |
| 26 / 27 | `target_y` | m | odom | current task target y |
| 27 / 28 | `target_z` | m | odom | current task target z |
| 28 / 29 | `target_yaw` | rad | odom | current task target yaw about +z |
| 29 / 30 | `vF` | m/s | base | forward speed set by the task (0 after DONE/FAIL); controllers write it unchanged into cmd v |
| 30 / 31 | `gripper_state` | - | - | 0 open, 1 closing, 2 closed/attached (enums.gripper_state) |

#### Command: controller -> ROS, `/motm/control_cmd` (`std_msgs/msg/Float64MultiArray`, 10 elements)

| idx (0-based / MATLAB) | name | unit | frame | description |
|---|---|---|---|---|
| 0 / 1 | `version` | - | - | must equal the state's version |
| 1 / 2 | `k` | - | - | must echo the state's k (commands with another k are rejected) |
| 2 / 3 | `v` | m/s | base | base forward velocity command (-> /cmd_vel linear.x) |
| 3 / 4 | `omega` | rad/s | base | base yaw-rate command (-> /cmd_vel angular.z) |
| 4 / 5 | `qd1` | rad/s | joint | tm_joint_1 velocity command |
| 5 / 6 | `qd2` | rad/s | joint | tm_joint_2 velocity command |
| 6 / 7 | `qd3` | rad/s | joint | tm_joint_3 velocity command |
| 7 / 8 | `qd4` | rad/s | joint | tm_joint_4 velocity command |
| 8 / 9 | `qd5` | rad/s | joint | tm_joint_5 velocity command |
| 9 / 10 | `qd6` | rad/s | joint | tm_joint_6 velocity command |

#### Task input (referee nodes only): `/motm/task_input` = state vector (31) + these 12 fields

| idx (0-based / MATLAB) | name | unit | frame | description |
|---|---|---|---|---|
| 0 / 1 | `truth_base_x` | m | world | true base_footprint x (Gazebo ground truth) |
| 1 / 2 | `truth_base_y` | m | world | true base_footprint y |
| 2 / 3 | `truth_base_yaw` | rad | world | true base_footprint yaw |
| 3 / 4 | `truth_obj_x` | m | world | true object centre x |
| 4 / 5 | `truth_obj_y` | m | world | true object centre y |
| 5 / 6 | `truth_obj_z` | m | world | true object centre z |
| 6 / 7 | `truth_obj_yaw` | rad | world | true object yaw |
| 7 / 8 | `truth_tcp_x` | m | world | true TCP x |
| 8 / 9 | `truth_tcp_y` | m | world | true TCP y |
| 9 / 10 | `truth_tcp_z` | m | world | true TCP z |
| 10 / 11 | `gripper_event` | - | - | result of the grasp manager's previous step (enums.gripper_event) |
| 11 / 12 | `gripper_err_mm` | mm | - | TCP-object error at the last grasp decision (ground truth) |

#### Enumerations

- `phase`: 0 = IDLE, 1 = APPROACH, 2 = REACH, 3 = GRASP, 4 = CARRY, 5 = PLACE, 6 = DONE, 7 = FAIL
- `gripper_state`: 0 = open, 1 = closing, 2 = closed_attached
- `gripper_event`: 0 = none, 1 = grasp_ok, 2 = grasp_rejected, 3 = release_done

<!-- END GENERATED -->


## Simulink harness and "How to add a controller"

### Harness (`matlab/motm_harness.slx`, generated by `matlab/build_harness.m`)
    state k (blocking)  ->  unpack (Demux -> Bus Creator: bus MotmState)  ->  Model block "controller"  ->  cmd bus (MotmCmd)
                                  | version, k                                                              |
                                  +--------------------------------------------------------> pack [version k v omega qd1..qd6] -> publish (echo k)
    done -> Stop Simulation

- Fixed-step discrete, Ts = 0.02 s (= the lockstep control period), normal mode. One Simulink step = one lockstep step: the first block waits (wall time) until state `k` arrives, the last one
  publishes the command with the same `k`; the sim is paused in between, so the wall time of a controller is irrelevant for the simulated time.
- The ROS side is `+motm/StateReceive.m` / `+motm/CmdSend.m` (MATLAB System blocks, interpreted execution) over `+motm/Link.m`. R2026b has **no blocking ROS 2 Subscribe block** (the library block only has
  "At sample time" / "Immediately on arrival"), which is why the blocking receive is done in MATLAB. Duplicate states (the sim re-publishes while it waits) are dropped, a gap or a version mismatch is an error.
- Stops at DONE/FAIL (+25 steps, as the Python controllers), when lockstep reports `finished`, when it reports `aborted` (error with the reason), when no state arrives (first state 600 s, later 60 s),
  or at `MaxSteps` (100000).
- Domain: MATLAB joins the ROS domain from `MOTM_DOMAIN_ID` (`start_matlab.sh --domain N` sets it; `demo_env.sh` exports 77; `simulink_run_episode.sh` uses its random domain). MATLAB needs ~3-5 s for
  discovery after it started; lockstep waits up to 600 s for the first command and re-publishes state 0 every 2 s, so a late MATLAB simply joins.
- Timing (`motm.Link.summary`, JSON via `'StatsFile'`): `controller_ms` = state received -> command ready (unpack + controller model + pack), `sim_step_ms` = command sent -> next state received.

### How to add a controller
1. `motm_new_controller('my_ctl')` (MATLAB, in `matlab/`) - copies `matlab/controllers/k0_test.slx` to `matlab/controllers/my_ctl.slx`. (Or copy the file by hand.)
2. Open it and replace the contents between the ports; **keep the two ports as they are**:
   - Inport `state`, data type `Bus: MotmState` - all 31 state fields as scalar doubles with the names of `motm_interface_layout().state.names` (`state.q1`, `state.obj_x`, `state.phase`, `state.vF`, ...).
   - Outport `cmd`, data type `Bus: MotmCmd` - `v`, `omega`, `qd1`..`qd6`. `version` and `k` are added by the harness (you cannot get the echo wrong). `v` should normally be `state.vF`.
   - Keep: fixed-step discrete solver with step 0.02, `InitFcn = motm_buses` (creates the bus objects), no continuous states. Parameters (gains, ...) go in the model workspace (see `Kp`, `q_ready` in k0_test).
3. Run it: `motm_run_episode('my_ctl')` in MATLAB (a lockstep sim has to be running: demo Terminal 1, or `./start_matlab.sh --domain N ...`), or
   `src/motm_task/scripts/simulink_run_episode.sh <tag> my_ctl` for a complete isolated headless episode, or Terminal 3 of the demo: `ros2 run motm_task demo_run_simulink my_ctl`.
   The harness sets `ModelName` of its Model block `controller` for you (`set_param('motm_harness/controller','ModelName','my_ctl')`); that is the only thing that changes between controllers.
4. After DONE/FAIL the result is in `/task/result` (Terminal 1 / `demo_run` print it); the wall time per step is printed by MATLAB at the end.
The controllers are simulation-only here (the harness uses interpreted MATLAB System blocks); a controller model itself can be anything Simulink can simulate in a model reference (Normal mode).


Ready-made controllers (k_ref = REFERENCE/TEMPLATE, K1-K5 first versions): see `docs/controllers.md`.
