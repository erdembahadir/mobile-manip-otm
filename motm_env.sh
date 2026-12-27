# Source this file (do not execute it):   source ~/omron_ws/motm_env.sh
# One DDS setup for the whole motm project: the Gazebo sim terminal AND MATLAB (start_matlab.sh sources it).
# It replaces the `sim_mode` alias for this project and leaves the Zenoh/Jackal setup in ~/.bashrc untouched
# (it only changes the shell that sources it).

# Drop the Jackal Zenoh client settings in this shell only.
unset RMW_IMPLEMENTATION ZENOH_CONFIG_OVERRIDE FASTDDS_BUILTIN_TRANSPORTS
# MATLAB R2026b bundles ROS 2 Jazzy with rmw_fastrtps_cpp (Fast DDS 2.14.5) -> use Fast DDS on both sides.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# Domain: MOTM_DOMAIN_ID if set (demo_env.sh -> 77, task_run_episode.sh / simulink_run_episode.sh -> a random one per episode), else 42.
export ROS_DOMAIN_ID=${MOTM_DOMAIN_ID:-42}
# Keep discovery on this machine (isolated from the Jackal network). MATLAB works with it; it is not required.
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# A ros2 daemon started under another RMW/domain would show stale/empty graphs.
if command -v ros2 >/dev/null 2>&1; then ros2 daemon stop >/dev/null 2>&1; fi
