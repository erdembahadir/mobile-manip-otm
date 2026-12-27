#!/bin/bash
# One lockstep episode with the task manager and a test controller; saves /task/result to $OUT (default /tmp/task_<tag>.json).
#   usage: task_run_episode.sh <tag> <controller exe> "<ros args for the controller>" "<extra launch args>"
#   e.g.   task_run_episode.sh pass dummy_controller "-p steps:=100000" ""                   (drive straight, arm still -> FAIL by pass_margin)
#          task_run_episode.sh pick task_test_controller "" "x:=2.0 y:=0.0"                   (scripted pick and place -> DONE)
# The previous simulation must have exited. The sim is stopped (Ctrl-C of the launch) at the end.
TAG=${1:?tag}; CTL=${2:?controller}; CARGS=$3; LEX=$4; OUT=${OUT:-/tmp/task_$TAG.json}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash; source ~/omron_ws/install/setup.bash; source ~/omron_ws/motm_env.sh
# isolate this episode from any stray simulation (other ROS domain, own gz partition)
export ROS_DOMAIN_ID=$((100 + RANDOM % 100)) GZ_PARTITION=motm_${TAG}_$$
setsid ros2 launch motm_bringup sim.launch.py headless:=true controller_interface:=true task_manager:=true $LEX \
   world:=$(ros2 pkg prefix motm_bringup)/share/motm_bringup/worlds/motm_task.sdf > /tmp/task_sim_$TAG.log 2>&1 &
LP=$!
python3 $HERE/task_result_collect.py $OUT 300 &
CP=$!
sleep 8
ros2 run motm_task $CTL --ros-args $CARGS > /tmp/task_ctl_$TAG.log 2>&1 &
wait $CP
kill -INT $LP; for i in $(seq 1 20); do kill -0 $LP 2>/dev/null || break; sleep 1; done
kill -KILL -- -$LP 2>/dev/null; sleep 1       # (its own process group: setsid)
echo "result saved to $OUT"
