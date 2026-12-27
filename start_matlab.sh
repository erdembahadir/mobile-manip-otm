#!/usr/bin/env bash
# Start MATLAB with the motm DDS settings. Any arguments are passed to matlab, e.g.
#   ./start_matlab.sh                       # desktop
#   ./start_matlab.sh -batch "motm_ros_smoke_test"
#   ./start_matlab.sh --domain 77 -batch "motm_run_episode('k0_test')"
# MATLAB joins the ROS domain of the episode: set MOTM_DOMAIN_ID (demo_env.sh does: 77) or pass --domain N as the first arguments.
if [ "$1" = "--domain" ]; then export MOTM_DOMAIN_ID="$2"; shift 2; fi
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/motm_env.sh"
MATLAB_BIN="${MATLAB_BIN:-$HOME/MATLAB/R2026b/bin/matlab}"
exec "$MATLAB_BIN" -sd "$HERE/matlab" "$@"
