#!/bin/bash
# Phase 4 first evaluation: every Simulink controller x vF, one ISOLATED episode each (static cube, no noise), then the metrics table.
#   usage: phase4_eval.sh [vF list = "0.2 0.3 0.4"] [controllers = "k1_pid k2_pinv k3_qp k4_mpc k5_smc k_ref"]
# Per-run raw files: ~/omron_ws/progress_report/data/runs/<tag>.json{,.full,.meta}, <tag>_sl.json (Simulink timing + controller counters, MATLAB log)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
D=~/omron_ws/progress_report/data
VFS=${1:-"0.2 0.3 0.4"}; CTLS=${2:-"k1_pid k2_pinv k3_qp k4_mpc k5_smc k_ref"}
for v in $VFS; do for c in $CTLS; do
  tag=E_${c}_${v}
  [ -f $D/runs/$tag.json ] && continue
  for try in 1 2 3; do      # a sim bring-up hang (rare) is retried; the run is deterministic, so a retry gives the same result
    OUT=$D/runs/$tag.json bash $HERE/simulink_run_episode.sh $tag $c "x:=0.0 y:=0.0 vF:=$v" > $D/runs/$tag.log 2>&1 && break
    echo "$tag: attempt $try failed, retrying" >> $D/eval_retries.log
  done
  cp /tmp/sl_${tag}_stats.json $D/runs/${tag}_sl.json 2>/dev/null; cp /tmp/sl_${tag}_matlab.log $D/runs/${tag}_matlab.log 2>/dev/null
done; done
source /opt/ros/jazzy/setup.bash; source ~/omron_ws/install/setup.bash
python3 $HERE/phase4_metrics.py $D
