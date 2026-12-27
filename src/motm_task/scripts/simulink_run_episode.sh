#!/bin/bash
# ONE isolated lockstep episode with a SIMULINK controller, end to end: headless sim + task manager + MATLAB (matlab/motm_run_episode.m).
# Own random ROS domain + gz partition (MATLAB joins the same domain via MOTM_DOMAIN_ID), process-group cleanup like task_run_episode.sh.
#   usage: simulink_run_episode.sh <tag> [controller model = k0_test] ["<extra sim.launch args, e.g. vF:=0.2>"]
#   outputs: $OUT (default /tmp/task_<tag>.json = /task/result, + .states/.full/.meta for task_compare.py), /tmp/sl_<tag>_stats.json (wall times), /tmp/sl_<tag>_matlab.log
#   Two runs can be compared bit-for-bit:  python3 task_compare.py /tmp/task_A.json /tmp/task_B.json
TAG=${1:?tag}; CTL=${2:-k0_test}; LEX=$3; OUT=${OUT:-/tmp/task_$TAG.json}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MOTM_DOMAIN_ID=$((100 + RANDOM % 100)) GZ_PARTITION=motm_${TAG}_$$
source /opt/ros/jazzy/setup.bash; source ~/omron_ws/install/setup.bash; source ~/omron_ws/motm_env.sh
setsid ros2 launch motm_bringup sim.launch.py headless:=true controller_interface:=true task_manager:=true $LEX \
   world:=$(ros2 pkg prefix motm_bringup)/share/motm_bringup/worlds/motm_task.sdf > /tmp/task_sim_$TAG.log 2>&1 &
LP=$!
python3 $HERE/task_result_collect.py $OUT 600 &
CP=$!
# MATLAB needs ~30 s to start and ~3-5 s for DDS discovery; the sim waits for its first command (600 s)
setsid ~/omron_ws/start_matlab.sh -batch "motm_run_episode('$CTL','StatsFile','/tmp/sl_${TAG}_stats.json');" > /tmp/sl_${TAG}_matlab.log 2>&1 &
MP=$!
# watchdog: the sim's bring-up occasionally hangs ("controller_manager/set_parameters did not answer") -> MATLAB exits with the abort; do not wait 600 s for the result
T0=$SECONDS; DEAD=0; FAILED=0
while kill -0 $CP 2>/dev/null; do
  sleep 2
  if ! kill -0 $MP 2>/dev/null; then DEAD=$((DEAD+1)); else DEAD=0; fi
  if [ $DEAD -ge 10 ] || [ $((SECONDS-T0)) -gt 480 ]; then FAILED=1; kill $CP 2>/dev/null; break; fi
done
for i in $(seq 1 30); do kill -0 $MP 2>/dev/null || break; sleep 1; done      # MATLAB stops by itself after DONE/FAIL
kill -INT $LP; for i in $(seq 1 20); do kill -0 $LP 2>/dev/null || break; sleep 1; done
kill -KILL -- -$LP 2>/dev/null; kill -KILL -- -$MP 2>/dev/null; sleep 1
grep -E "^\[motm\]|^\[simulink\] k=.*" /tmp/sl_${TAG}_matlab.log | grep -E "episode|wall|ERROR|harness" 
[ $FAILED = 1 ] && { echo "EPISODE FAILED (sim abort / MATLAB error): see /tmp/task_sim_$TAG.log and /tmp/sl_${TAG}_matlab.log"; rm -f $OUT $OUT.full $OUT.meta $OUT.states; }
echo "result saved to $OUT   (MATLAB log /tmp/sl_${TAG}_matlab.log, stats /tmp/sl_${TAG}_stats.json)"
[ $FAILED = 1 ] && exit 2
exit 0
