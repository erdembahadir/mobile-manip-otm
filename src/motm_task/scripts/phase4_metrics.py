#!/usr/bin/env python3
"""Phase 4 metrics from the saved runs (progress_report/data/runs/E_<controller>_<vF>.*): writes phase4_first_eval.csv and per-run state streams (CSV).

Definitions
  success / phase / grasp decision error : /task/result of the task manager (error = |TCP - cube centre| at the decision instant, ground truth)
  TCP acceleration : TCP position in the ODOM frame, p = T_odom_base(odom estimate) * T_base_armbase * FK(q_measured) at every control step (Ts = 0.02 s);
                     second derivative with a Savitzky-Golay filter (window 9 samples = 0.18 s, polynomial order 3) to keep the measurement noise out;
                     |a| = Euclidean norm. Reported mean, 95th percentile and max over the manipulation part of the episode (REACH .. PLACE, i.e. phase 2..5).
  compute time     : wall time per step inside Simulink, state received -> command ready (unpack + controller + pack), whole episode.
  clamps           : joint-limit and rate clamps counted by the controller layer; qp_fail = QP failures that fell back to the DLS solution; lockstep clamps from the sim.
usage: phase4_metrics.py <progress_report/data dir>"""
import csv
import glob
import json
import os
import sys

import numpy as np
from scipy.signal import savgol_filter

from motm_task import interface as I
from motm_task.kinematics import Kin, T_base_armbase, platform_params

D = sys.argv[1]
kin, T_ab = Kin(), T_base_armbase(platform_params())
names = list(I.STATE_NAMES) if hasattr(I, 'STATE_NAMES') else [n for n, _ in sorted(I.S.items(), key=lambda kv: kv[1])]
TS = 0.02
rows = []
os.makedirs(f'{D}/streams', exist_ok=True)
for f in sorted(g for g in glob.glob(f'{D}/runs/E_*.json') if not g.endswith('_sl.json')):
    tag = os.path.basename(f)[:-5]
    ctl, vf = tag[2:].rsplit('_', 1)
    r = json.load(open(f))
    meta = json.load(open(f + '.meta'))
    S = np.array(json.load(open(f + '.full')))
    end_k = int(r['lockstep']['end_k']) if r.get('lockstep') else len(S) - 1
    S = S[:end_k + 1]
    sl = json.load(open(f'{D}/runs/{tag}_sl.json')) if os.path.exists(f'{D}/runs/{tag}_sl.json') else {}
    P = np.zeros((len(S), 3))
    for i, s in enumerate(S):
        x = dict(zip(names, s))
        c, sn = np.cos(x['base_theta']), np.sin(x['base_theta'])
        T_ob = np.array([[c, -sn, 0, x['base_x']], [sn, c, 0, x['base_y']], [0, 0, 1, 0], [0, 0, 0, 1]])
        P[i] = (T_ob @ T_ab @ kin.fk([x[f'q{j}'] for j in range(1, 7)]))[:3, 3]
    A = savgol_filter(P, 9, 3, deriv=2, delta=TS, axis=0)
    an = np.linalg.norm(A, axis=1)
    ph = S[:, names.index('phase')]
    m = (ph >= 2) & (ph <= 5)
    # per-step stream for plotting
    with open(f'{D}/streams/{tag}.csv', 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(names + ['tcp_x', 'tcp_y', 'tcp_z', 'acc_norm'])
        for s, p, a in zip(S, P, an):
            w.writerow([f'{v:.9g}' for v in s] + [f'{v:.6f}' for v in p] + [f'{a:.5f}'])
    g, cs, ls = r.get('grasp') or {}, sl.get('controller_stats') or {}, r.get('lockstep') or {}
    cm = sl.get('controller_ms') or {}
    pt = r['phase_times_s']
    cube = meta.get('cube_last') or [float('nan')] * 3
    rows.append(dict(controller=ctl, vF=float(vf), success=int(r['success']), phase_reached=r['phase_reached'], fail_reason=r.get('fail_reason', ''),
                     episode_time_s=r['episode_time_s'], t_reach=pt.get('REACH', ''), t_grasp=pt.get('GRASP', ''), t_done=pt.get('DONE', ''),
                     grasp_err_decision_mm=g.get('err_decision_mm', ''), grasp_err_call_mm=g.get('err_call_mm', ''),
                     acc_mean=round(float(an[m].mean()), 4) if m.any() else '', acc_max=round(float(an[m].max()), 4) if m.any() else '', acc_p95=round(float(np.percentile(an[m], 95)), 4) if m.any() else '',
                     compute_ms_mean=round(cm.get('mean', float('nan')), 3), compute_ms_p95=round(cm.get('p95', float('nan')), 3), compute_ms_max=round(cm.get('max', float('nan')), 3),
                     joint_limit_clamps=cs.get('joint_limit_clamps', ''), rate_clamps=cs.get('rate_clamps', ''), qp_fail=cs.get('qp_fail', 0),
                     min_manipulability=round(cs.get('min_manipulability', float('nan')), 4) if cs else '', lockstep_clamps=ls.get('clamps_total', ''),
                     cube_final_x=round(cube[0], 3), cube_final_y=round(cube[1], 3), cube_final_z=round(cube[2], 3), steps=end_k))
order = {'k1_pid': 1, 'k2_pinv': 2, 'k3_qp': 3, 'k4_mpc': 4, 'k5_smc': 5, 'k_ref': 6}
rows.sort(key=lambda r: (r['vF'], order.get(r['controller'], 9)))
out = f'{D}/phase4_first_eval.csv'
with open(out, 'w', newline='') as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
    w.writeheader()
    w.writerows(rows)
print(f'wrote {out} ({len(rows)} runs)')
hdr = ('controller', 'vF', 'success', 'phase_reached', 'grasp_err_decision_mm', 'acc_mean', 'acc_max', 'compute_ms_mean', 'compute_ms_p95', 'compute_ms_max', 'joint_limit_clamps', 'rate_clamps', 'qp_fail')
print(' | '.join(hdr))
for r in rows:
    print(' | '.join(str(r[h]) for h in hdr))
