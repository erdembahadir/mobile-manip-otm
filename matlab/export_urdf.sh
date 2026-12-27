#!/usr/bin/env bash
# Regenerate matlab/motm.urdf (expanded URDF with absolute mesh paths) from the xacro. Re-run after any change of the model/params.
source /opt/ros/jazzy/setup.bash; source ~/omron_ws/install/setup.bash
exec python3 ~/omron_ws/src/motm_description/scripts/export_urdf.py "${1:-$HOME/omron_ws/matlab/motm.urdf}"
