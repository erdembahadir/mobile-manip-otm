#!/bin/bash
# ONE isolated Simulink episode WITH Gazebo camera sensors (headless EGL rendering on the NVIDIA GPU, no desktop capture) -> intermediate videos.
#   usage: video_run_episode.sh <tag> <controller model> <vF> <outdir> ["extra sim launch args"]  [env MOTM_PARAM_OVERRIDE='off_x=0.02' for the rejected-grasp clip]
#   outputs: <outdir>/{chase,side,grasp}.{mkv,json} (sim-time stamped frames, intermediate - NOT for git), <outdir>/run.json{,.full,.meta,.states},
#            <outdir>/t0.txt (sim time of k=0), <outdir>/sim.log, matlab.log
TAG=${1:?tag}; CTL=${2:?controller}; VF=${3:?vF}; DIR=${4:?outdir}; LEX=$5
mkdir -p $DIR; OUT=$DIR/run.json
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MOTM_DOMAIN_ID=$((100 + RANDOM % 100)) GZ_PARTITION=motm_${TAG}_$$
source /opt/ros/jazzy/setup.bash; source ~/omron_ws/install/setup.bash; source ~/omron_ws/motm_env.sh
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
rm -f $DIR/stop
setsid ros2 launch motm_bringup sim.launch.py headless:=true controller_interface:=true task_manager:=true x:=0.0 y:=0.0 vF:=$VF video_cams:=true $LEX \
   world:=$(ros2 pkg prefix motm_bringup)/share/motm_bringup/worlds/motm_task_video.sdf > $DIR/sim.log 2>&1 &
LP=$!
setsid python3 $HERE/video_record.py $DIR/rec $DIR/stop > $DIR/rec.log 2>&1 &
RP=$!
python3 $HERE/task_result_collect.py $OUT 600 &
CP=$!
setsid ~/omron_ws/start_matlab.sh -batch "motm_run_episode('$CTL','StatsFile','$DIR/stats.json');" > $DIR/matlab.log 2>&1 &
MP=$!
T0=$SECONDS; DEAD=0; FAILED=0
while kill -0 $CP 2>/dev/null; do
  sleep 2
  if ! kill -0 $MP 2>/dev/null; then DEAD=$((DEAD+1)); else DEAD=0; fi
  if [ $DEAD -ge 10 ] || [ $((SECONDS-T0)) -gt 900 ]; then FAILED=1; kill $CP 2>/dev/null; break; fi
done
for i in $(seq 1 30); do kill -0 $MP 2>/dev/null || break; sleep 1; done
touch $DIR/stop; for i in $(seq 1 60); do kill -0 $RP 2>/dev/null || break; sleep 1; done
grep -o "bring-up done, sim t=[0-9.]*" $DIR/sim.log | sed 's/.*t=//' > $DIR/t0.txt
kill -INT $LP; for i in $(seq 1 20); do kill -0 $LP 2>/dev/null || break; sleep 1; done
kill -KILL -- -$LP 2>/dev/null; kill -KILL -- -$MP 2>/dev/null; kill -KILL -- -$RP 2>/dev/null; sleep 1
cat $DIR/rec.log
[ $FAILED = 1 ] && { echo "EPISODE FAILED: see $DIR/sim.log $DIR/matlab.log"; exit 2; }
echo "done: $DIR (t0 = $(cat $DIR/t0.txt))"
