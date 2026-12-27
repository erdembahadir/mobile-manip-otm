"""Terminal 3 of the demo: start the controller, wait for the episode result, print it readably, exit.
   ros2 run motm_task demo_run [--ros-args -p y_path:=0.0 ...]          the scripted Python test controller (pick and place)
   ros2 run motm_task demo_run_simulink [controller_model]               the Simulink harness (matlab/motm_run_episode.m), default k0_test
Both: same join / refusal / abort messages (the check reads /lockstep/status first)."""
import json
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64MultiArray, String

from motm_task import interface as I

from motm_task.task_test_controller import Ctl


PHASE_NAME = {v: k for k, v in I.PHASE.items()}
_CLEANUP = []


def _exit(code):
    for f in _CLEANUP:
        try:
            f()
        except Exception:
            pass
    sys.stdout.flush()
    os._exit(code)


class SimulinkCtl:
    """Runs matlab/motm_run_episode.m in MATLAB (joins ROS_DOMAIN_ID via MOTM_DOMAIN_ID, taken from this shell's ROS_DOMAIN_ID) and relays its [motm]/[simulink] lines."""

    def __init__(self, model):
        import subprocess
        import threading
        self.model, self.stats_file = model, f'/tmp/motm_simulink_stats_{os.getpid()}.json'
        env = dict(os.environ, MOTM_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID', '77'))
        cmd = [os.path.expanduser('~/omron_ws/start_matlab.sh'), '-batch', f"motm_run_episode('{model}','StatsFile','{self.stats_file}');"]
        self.proc = subprocess.Popen(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
        _CLEANUP.append(self.stop)
        threading.Thread(target=self._relay, daemon=True).start()

    def _relay(self):
        for line in self.proc.stdout:
            if line.startswith(('[motm]', '[simulink]')) or 'rror' in line:
                print(line.rstrip(), flush=True)

    def stop(self):
        import signal
        if self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass

    def describe(self):
        try:
            st = json.load(open(self.stats_file))
        except Exception:
            return 'controller: Simulink harness (no stats file)'
        c, w = st['controller_ms'], st['sim_step_ms']
        return (f"controller: Simulink model '{self.model}', {st['steps']} steps; controller wall time per step [ms]: mean {c['mean']:.3f} "
                f"median {c['median']:.3f} p95 {c['p95']:.3f} max {c['max']:.3f}; sim step wall [ms] mean {w['mean']:.1f}")


def check_simulation(timeout=20.0):
    """Read the latched /lockstep/status and refuse to start if an episode is already running / aborted / finished."""
    import time
    node = Node('demo_run_check')
    got = []
    node.create_subscription(String, '/lockstep/status', lambda m: got.append(json.loads(m.data)),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    t0 = time.time()
    st = None
    while time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
        if got:
            st = got[-1]
            if st['state'] != 'starting':
                break
    node.destroy_node()
    dom = os.environ.get('ROS_DOMAIN_ID', '?')
    if st is None:
        print(f'No simulation found (ROS_DOMAIN_ID={dom}). Start Terminal 1 first (and source demo_env.sh in this terminal).', flush=True)
        return False
    if st['state'] == 'starting':
        print('The simulation is still starting up (the controllers are being activated); run again in a few seconds.', flush=True)
        return False
    if st['state'] == 'running' and st['k'] > 0:
        print(f"An episode is ALREADY RUNNING (k={st['k']}) with another controller. Ctrl-C Terminal 1, launch it again, then run this command.", flush=True)
        return False
    if st['state'] == 'aborted':
        print(f"The last episode was ABORTED: {st['reason']}\nCtrl-C Terminal 1, launch it again, then run this command.", flush=True)
        return False
    if st['state'] == 'finished':
        print('The episode has already FINISHED. Ctrl-C Terminal 1, launch it again, then run this command.', flush=True)
        return False
    return True


class Result(Node):
    def __init__(self, ctl):
        super().__init__('demo_run')
        self.ctl, self.cube = ctl, None
        self.phase = None
        self.create_subscription(Float64MultiArray, I.LAYOUT['state_topic'], self.on_state, 10)
        self.create_subscription(String, '/lockstep/status', self.on_status, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/task/result', self.on_result, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._dead_since = None
        self.create_timer(1.0, self.check_ctl)
        self.create_subscription(PoseStamped, '/object_pose', lambda m: setattr(self, 'cube', (m.pose.position.x, m.pose.position.y, m.pose.position.z)), 10)

    def check_ctl(self):
        proc = getattr(self.ctl, 'proc', None)
        if proc is None or proc.poll() is None:
            return
        if self._dead_since is None:
            self._dead_since = time.monotonic()
        elif time.monotonic() - self._dead_since > 4.0:          # MATLAB is gone and no /task/result came (a result would have exited us already)
            print(f'\nThe Simulink controller (MATLAB) stopped with exit code {proc.returncode} before the episode ended -- see the [motm] lines above.\n'
                  'Ctrl-C Terminal 1, launch it again, then run this command.', flush=True)
            _exit(1)

    def on_state(self, m):
        ph, t = int(m.data[I.S['phase']]), m.data[I.S['t']]
        if self.phase is None:
            print('EPISODE STARTED  (t=0, v=vF, base on y=y_path)', flush=True)
        if ph != self.phase:
            print(f't={t:6.2f} s   {PHASE_NAME.get(self.phase, "-") if self.phase is not None else "-":9s} -> {PHASE_NAME.get(ph, "?")}', flush=True)
            self.phase = ph

    def on_status(self, m):
        st = json.loads(m.data)
        if st['state'] == 'aborted':
            print(f"\nEPISODE ABORTED: {st['reason']}\nCtrl-C Terminal 1, launch it again, then run this command.", flush=True)
            _exit(1)

    def on_result(self, m):
        r = json.loads(m.data)
        print('\n=============== /task/result ===============')
        print(('SUCCESS' if r['success'] else 'FAIL') + f"   phase reached: {r['phase_reached']}   episode time: {r['episode_time_s']} s")
        if r['fail_reason']:
            print('reason:', r['fail_reason'])
        print('phase times [s]:', ', '.join(f'{k} {v}' for k, v in r['phase_times_s'].items()))
        for name in ('grasp', 'release'):
            e = r.get(name)
            if e:
                print(f'{name}: ' + ', '.join(f'{k}={v}' for k, v in e.items() if k != 'event'))
        ls = r.get('lockstep') or {}
        print('lockstep: ' + ', '.join(f'{k}={v}' for k, v in ls.items() if k not in ('wall_step_ms_max',)))
        if hasattr(self.ctl, 'describe'):
            time.sleep(2.0)                      # MATLAB writes its stats file when the Simulink run ends
            print(self.ctl.describe())
        else:
            st = self.ctl.stats
            print(f"controller: min manipulability {st['min_manipulability']:.4f}, joint-limit clamps {st['joint_limit_clamps']}, rate clamps {st['rate_clamps']}")
        if self.cube:
            print('cube (ground truth) at the end: x=%.3f y=%.3f z=%.3f' % self.cube)
        _exit(0)


def main(simulink=False):
    rclpy.init()
    if not check_simulation():
        _exit(1)
    args = [a for a in sys.argv[1:] if not a.startswith('-')]
    if '--simulink' in sys.argv:
        simulink = True
    if simulink:
        ctl = SimulinkCtl(args[0] if args else 'k0_test')
        print(f"Simulink controller '{ctl.model}' started (MATLAB takes ~30 s to start + a few s to join); waiting for the episode (Ctrl-C to abort) ...", flush=True)
        ex = SingleThreadedExecutor()
    else:
        ctl = Ctl()
        ex = SingleThreadedExecutor()
        ex.add_node(ctl)
        print('controller started; waiting for the simulation / episode (Ctrl-C to abort) ...', flush=True)
    res = Result(ctl)
    ex.add_node(res)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    _exit(0)


def main_simulink():
    main(simulink=True)
