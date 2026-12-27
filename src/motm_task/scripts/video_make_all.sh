#!/bin/bash
# Compose all report videos from the intermediate recordings:   video_make_all.sh <workdir with <ctrl>_0.3/ and k3_reject/ run dirs> <outdir>
W=${1:?}; O=${2:?}; mkdir -p $O
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; ST=~/omron_ws/progress_report/data/streams
t0() { cat $1/t0.txt; }
ev() { python3 -c "import json;m=json.load(open('$1/run.json.meta'));e=[x for x in m['events'] if x['event']=='grasp'][0];print(e['t_call'],e['t_decision'])"; }
# (1) main demo: k3_qp at 0.3 m/s, full episode, composite + the three cameras at full size
d=$W/k3_qp_0.3; [ -d $d ] || d=$W/k3_0.3
python3 $HERE/video_compose.py --rec $d/rec --stream $ST/E_k3_qp_0.3.csv --meta $d/run.json.meta --t0 $(t0 $d) --ctrl "K3 QP" --vf 0.3 --t-from 0 --out $O/ana_demo_k3_qp_vF0.3.mp4
for c in chase side grasp; do
python3 $HERE/video_compose.py --rec $d/rec --stream $ST/E_k3_qp_0.3.csv --meta $d/run.json.meta --t0 $(t0 $d) --ctrl "K3 QP" --vf 0.3 --t-from 0 --layout full:$c --out $O/ana_demo_k3_qp_vF0.3_$c.mp4
done
# (2) one short clip per controller around the pick (grasp camera main, chase + side as insets)
for c in k1_pid k2_pinv k3_qp k4_mpc k5_smc; do
  d=$W/${c}_0.3; [ $c = k3_qp ] && d=$W/k3_0.3
  read tc td < <(ev $d)
  name=$(echo $c | python3 -c "import sys;print({'k1_pid':'K1 PID','k2_pinv':'K2 Pseudo-inverse','k3_qp':'K3 QP','k4_mpc':'K4 MPC','k5_smc':'K5 SMC'}[sys.stdin.read().strip()])")
  python3 $HERE/video_compose.py --rec $d/rec --stream $ST/E_${c}_0.3.csv --meta $d/run.json.meta --t0 $(t0 $d) --ctrl "$name" --vf 0.3 --layout main:grasp \
     --t-from $(python3 -c "print(max(0,$tc-2.5))") --t-to $(python3 -c "print($td+3.0)") --out $O/klip_${c}_vF0.3.mp4
done
# (3) rejected grasp (K3 aims 20 mm off the cube in x)
d=$W/k3_reject
python3 - $d $ST/E_k3_qp_0.3.csv <<'PY'
import csv, json, sys
hdr = open(sys.argv[2]).readline().strip().split(',')[:31]
rows = json.load(open(sys.argv[1] + '/run.json.full'))
w = csv.writer(open(sys.argv[1] + '/stream.csv', 'w')); w.writerow(hdr); w.writerows(rows)
PY
read tc td < <(ev $d)
python3 $HERE/video_compose.py --rec $d/rec --stream $d/stream.csv --meta $d/run.json.meta --t0 $(t0 $d) --ctrl "K3 QP (test: 20 mm offset)" --vf 0.3 --layout main:grasp \
   --note "TEST: bilerek 20 mm sapma" --t-from $(python3 -c "print(max(0,$tc-2.5))") --t-to $(python3 -c "print($td+3.5)") --out $O/reddedilen_kavrama_k3_qp_vF0.3.mp4
