#!/usr/bin/env python3
"""Step C results as a table image (PNG) + CSV.   usage: report_table.py <phase4_first_eval.csv> <outdir>"""
import csv, sys, os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
src, out = sys.argv[1], sys.argv[2]
R = list(csv.DictReader(open(src)))
names = {'k1_pid': 'K1 PID', 'k2_pinv': 'K2 pinv', 'k3_qp': 'K3 QP', 'k4_mpc': 'K4 MPC', 'k5_smc': 'K5 SMC', 'k_ref': 'k_ref (ref.)'}
order = list(names)
R.sort(key=lambda r: (float(r['vF']), order.index(r['controller'])))
hdr = ['vF [m/s]', 'Controller', 'Result', 'Grasp err.\n[mm]', 'acc mean\n[m/s²]', 'acc p95\n[m/s²]', 'acc max\n[m/s²]', 'compute\nmean [ms]', 'compute\np95 [ms]', 'compute\nmax [ms]', 'rate\nclamps', 'joint-lim.\nclamps']
rows, csvrows = [], []
f = lambda r, k, d=2: f'{float(r[k]):.{d}f}'
for r in R:
    res = 'DONE' if str(r['success']).strip() in ('1', 'True', 'true') else 'FAIL'
    rows.append([f(r, 'vF', 1), names[r['controller']], res, f(r, 'grasp_err_decision_mm'), f(r, 'acc_mean'), f(r, 'acc_p95'), f(r, 'acc_max', 1),
                 f(r, 'compute_ms_mean'), f(r, 'compute_ms_p95'), f(r, 'compute_ms_max', 0), r['rate_clamps'], r['joint_limit_clamps']])
fig, ax = plt.subplots(figsize=(13.5, 0.42 * (len(rows) + 2))); ax.axis('off')
t = ax.table(cellText=rows, colLabels=hdr, loc='center', cellLoc='center'); t.auto_set_font_size(False); t.set_fontsize(9); t.scale(1, 1.5)
for (i, j), c in t.get_celld().items():
    c.set_edgecolor('#cccccc')
    if i == 0: c.set_facecolor('#1f3b57'); c.set_text_props(color='w', fontweight='bold'); c.set_height(c.get_height() * 1.5)
    else:
        vf = rows[i - 1][0]; c.set_facecolor({'0.2': '#f4f8fc', '0.3': '#ffffff', '0.4': '#f4f8fc'}[vf])
        if rows[i - 1][1].startswith('k_ref'): c.set_text_props(color='#666666', style='italic')
        if j == 6 and float(rows[i - 1][6]) > 2: c.set_text_props(color='#b00000')
ax.set_title('Phase 4 first evaluation: static cube, no noise, one episode per cell (acc = TCP acceleration in odom, REACH–PLACE; target 2 m/s²)', fontsize=10, pad=8)
fig.savefig(os.path.join(out, 'adim_c_tablo.png'), dpi=170, bbox_inches='tight')
with open(os.path.join(out, 'adim_c_tablo.csv'), 'w', newline='') as fh:
    w = csv.writer(fh); w.writerow([h.replace('\n', ' ') for h in hdr]); w.writerows(rows)
print('wrote table')
