# Source this in each of the three demo terminals:   source ~/omron_ws/src/motm_task/scripts/demo_env.sh [--no-nvidia]
# FIXED demo ROS domain + gz partition (the tests of task_run_episode.sh use their own random domains) and the project DDS settings.
# By default Gazebo (GUI + server rendering) and RViz run on the NVIDIA GPU via PRIME render offload (hybrid-graphics laptop);
# --no-nvidia (or MOTM_NO_NVIDIA=1) leaves the renderer selection alone (Mesa/Intel). Only this shell is affected.
source /opt/ros/jazzy/setup.bash
source ~/omron_ws/install/setup.bash
source ~/omron_ws/motm_env.sh                       # Fast DDS, localhost discovery, drops the Jackal Zenoh variables in this shell only
export MOTM_DOMAIN_ID=77 ROS_DOMAIN_ID=77          # MATLAB (start_matlab.sh) inherits MOTM_DOMAIN_ID
export GZ_PARTITION=motm_demo
if [ "$1" = "--no-nvidia" ] || [ -n "$MOTM_NO_NVIDIA" ]; then
  unset __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME __EGL_VENDOR_LIBRARY_FILENAMES
  echo "[demo_env] NVIDIA offload OFF (default renderer)"
elif [ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]; then
  export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
  export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
  echo "[demo_env] NVIDIA PRIME offload ON (Gazebo + RViz render on the NVIDIA GPU)"
fi
