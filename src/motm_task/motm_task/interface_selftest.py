"""Self-test of the interface layout, the generated MATLAB file and the perception frame math.  Run:  ros2 run motm_task interface_selftest"""
import os
import sys

import numpy as np

from motm_task import interface as I
from motm_task.perception import Perception, T_from_xyz_yaw, wrap, yaw_of

EXPECTED_STATE = (['version', 'k', 't', 'base_x', 'base_y', 'base_theta', 'base_v', 'base_omega'] + [f'q{i}' for i in range(1, 7)] +
                  [f'qd{i}' for i in range(1, 7)] + ['obj_x', 'obj_y', 'obj_z', 'obj_yaw', 'phase', 'target_x', 'target_y',
                                                     'target_z', 'target_yaw', 'vF', 'gripper_state'])
EXPECTED_CMD = ['version', 'k', 'v', 'omega'] + [f'qd{i}' for i in range(1, 7)]
fails = []


def check(name, ok, detail=''):
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")
    if not ok:
        fails.append(name)


def main():
    check('state layout == specified order (31)', I.STATE_NAMES == EXPECTED_STATE and I.N_STATE == 31)
    check('cmd layout == specified order (10)', I.CMD_NAMES == EXPECTED_CMD and I.N_CMD == 10)
    check('names unique', len(set(I.STATE_NAMES)) == I.N_STATE and len(set(I.CMD_NAMES)) == I.N_CMD)
    s = I.pack_state(k=7, t=1.5, q3=0.25, phase=I.PHASE['REACH'])
    u = I.unpack_state(s)
    check('pack/unpack round trip', u['k'] == 7 and u['q3'] == 0.25 and u['phase'] == 2 and u['version'] == I.VERSION)

    # generated MATLAB file is up to date
    sys.path.insert(0, os.path.join(os.path.dirname(I.__file__), '..', 'scripts'))
    try:
        import gen_interface_layout as G
        ws_m = os.path.join(os.environ.get('MOTM_WS', os.path.expanduser('~/omron_ws')), 'matlab', 'motm_interface_layout.m')
        check('matlab/motm_interface_layout.m is up to date', open(ws_m).read() == G.gen_matlab(I.LAYOUT))
    except ImportError:
        print('[skip] generator not importable from the installed package')

    # ---- perception frame maths ----
    rng = np.random.default_rng(3)
    T_wb = T_from_xyz_yaw(2.0, 0.3, 0.0, 0.4)                          # true base pose in the world
    p_w = (2.6, -1.0, 0.715, 0.2)
    P = Perception()
    check('default rate is 30 Hz, noise and delay off', abs(1.0 / P.period - 30.0) < 1e-9 and P.noise_pos_std == 0 and P.delay == 0)
    po = P.update(0.0, T_wb, T_wb, p_w)
    check('no drift, odom == world: p_odom == p_world', np.allclose(po, p_w, atol=1e-12), str(np.round(po, 4)))
    T_off = T_from_xyz_yaw(-1.0, 0.5, 0.0, -0.7)                       # odom origin elsewhere
    po = Perception(rate_hz=0).update(0.0, T_off @ T_wb, T_wb, p_w)
    exp = T_off @ T_from_xyz_yaw(*p_w)
    check('odom origin offset: p_odom == T_off * p_world', np.allclose(po[:3], exp[:3, 3]) and abs(wrap(po[3] - yaw_of(exp))) < 1e-12)
    E = T_from_xyz_yaw(0.05, -0.02, 0.0, 0.03)                         # odometry drift of the base estimate
    T_ob = T_off @ T_wb @ E
    po = Perception(rate_hz=0).update(0.0, T_ob, T_wb, p_w)
    p_base_true = np.linalg.inv(T_wb) @ T_from_xyz_yaw(*p_w)
    p_base_seen = np.linalg.inv(T_ob) @ T_from_xyz_yaw(*po)
    check('robot-relative: object relative to the base estimate == true relative pose', np.allclose(p_base_seen, p_base_true, atol=1e-12))
    check('odometry drift shifts the perceived object in odom (not equal to the drift-free value)',
          np.linalg.norm(np.array(po[:3]) - (T_off @ T_from_xyz_yaw(*p_w))[:3, 3]) > 0.01)
    # noise / determinism
    a = Perception(noise_pos_std=0.01, noise_yaw_std=0.02, rate_hz=0, seed=5)
    b = Perception(noise_pos_std=0.01, noise_yaw_std=0.02, rate_hz=0, seed=5)
    xs = [a.update(t * 0.02, T_wb, T_wb, p_w) for t in range(2000)]
    ys = [b.update(t * 0.02, T_wb, T_wb, p_w) for t in range(2000)]
    check('noise is deterministic for a fixed seed', xs == ys)
    d = np.array(xs) - np.array(p_w)
    check('noise std matches the parameter', abs(d[:, 0].std() - 0.01) < 0.001 and abs(d[:, 3].std() - 0.02) < 0.002,
          f'std x={d[:, 0].std() * 1e3:.2f} mm yaw={d[:, 3].std():.4f} rad')
    # rate: sample-and-hold at 30 Hz with a 50 Hz update
    P = Perception(rate_hz=30.0)
    vals = [P.update(t * 0.02, T_wb, T_wb, (t * 0.02, 0, 0, 0))[0] for t in range(100)]          # 2 s, object moves along x
    n_new = len({round(v, 9) for v in vals})
    check('rate 30 Hz: ~30 fresh samples per second', 58 <= n_new <= 62, f'{n_new} distinct values in 2 s')
    # delay
    P = Perception(rate_hz=0, delay_s=0.1)
    vals = [P.update(t * 0.02, T_wb, T_wb, (t * 0.02, 0, 0, 0)) for t in range(30)]
    ok = all(v is None for v in vals[:5]) and all(abs(vals[i][0] - (i * 0.02 - 0.1)) < 1e-9 for i in range(5, 30))
    check('delay 0.1 s: value at t was sampled at t - 0.1', ok)
    print('\nSELFTEST', 'FAILED: ' + ', '.join(fails) if fails else 'PASSED')
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
