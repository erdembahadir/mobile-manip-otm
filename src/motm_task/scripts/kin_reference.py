#!/usr/bin/env python3
"""Reference values of the kinematics used by task_manager / lockstep / the Python test controller, for the MATLAB comparison (Step 5):
   T_base_footprint_tcp = T_base_armbase * Kin.fk(q)   and the controller's numerical 6x6 Jacobian (arm-base frame, rows [v; w]).
   Configurations: the ready pose + N random ones within the joint limits (seeded).      usage: kin_reference.py <out.json> [N=20]"""
import json
import sys
from types import SimpleNamespace

import numpy as np

from motm_task.kinematics import Kin, T_base_armbase, platform_params
from motm_task.task_test_controller import Ctl

out, n = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 20
P = platform_params()
kin = Kin()
T_ab = T_base_armbase(P)
rng = np.random.default_rng(12345)
qs = [np.array(P['arm_ready_pose'], float)] + [rng.uniform(kin.lo, kin.hi) for _ in range(n)]
rows = []
for q in qs:
    J, T_tcp = Ctl.jac(SimpleNamespace(kin=kin), q)
    rows.append({'q': q.tolist(), 'T_base_tcp': (T_ab @ kin.fk(q)).tolist(), 'T_armbase_tcp': T_tcp.tolist(), 'J_armbase': J.tolist()})
json.dump({'T_base_armbase': T_ab.tolist(), 'joint_names': kin.names, 'configs': rows}, open(out, 'w'))
print(f'wrote {out}: {len(rows)} configurations (ready + {n} random)')
