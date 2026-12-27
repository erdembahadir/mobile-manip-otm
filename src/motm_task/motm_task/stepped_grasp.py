"""stepped_grasp: the grasp manager for LOCKSTEP. Ramp, decision and attach/detach are driven by the control step, not by timers.

Per step k it needs /motm/task_input k (state t + ground truth) and /task/status k (gripper_cmd: 0 none, 1 grasp, 2 release) -- it processes step k
when both have arrived -- and answers /gripper/step_ack = [k, finger_left, finger_right (NaN = no command), gripper_event, err_mm].
lockstep_sync waits for that ack, publishes the finger command itself (like the arm command) and puts the event into the next task_input.
  grasp  : ramp the fingers closed over gripper_close_time of EPISODE time; at the first step at/after the end measure the TCP-object error
           (ground truth) and attach only if <= grasp_tolerance (decision step). Attach/detach are done while the sim is paused and confirmed
           through the DetachableJoint state topic before the ack is sent, so they take effect before the next physics step.
  release: detach at the start of the open ramp (same step), then ramp the fingers open; event release_done at the end of the ramp.
Events (JSON, episode time) go to /grasp_events as before.
"""
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String

from motm_task import interface as I
from motm_task.grasp_logic import grasp_event, grasp_ok, release_event, tcp_object_error
from motm_task.grasp_manager import GraspManager


class SteppedGrasp(GraspManager):
    def __init__(self):
        Node.__init__(self, 'grasp_manager')
        d = self.declare_parameter
        d('world_name', 'motm_task')
        d('robot_model', 'motm')
        d('parent_link', 'tm_link_6')
        d('object', 'cube')
        d('grasp_tolerance', 0.01)
        d('gripper_close_time', 0.4)
        d('gripper_open_time', 0.0)
        d('finger_open', 0.04)
        d('finger_closed', 0.016)
        d('attach_timeout', 3.0)
        g = lambda n: self.get_parameter(n).value
        self.world, self.model, self.parent_link, self.obj = g('world_name'), g('robot_model'), g('parent_link'), g('object')
        self.tol, self.t_close = float(g('grasp_tolerance')), float(g('gripper_close_time'))
        self.t_open = float(g('gripper_open_time')) or self.t_close
        self.f_open, self.f_closed = float(g('finger_open')), float(g('finger_closed'))
        self.attach_timeout = float(g('attach_timeout'))
        self._gz, self._gz_lock = None, __import__('threading').Lock()
        self.plugin_added = False
        self.gz_state = None
        self.mode = 'idle'                    # idle | closing | holding | rejected | opening
        self.f_cur = self.f_open
        self.t_call = self.t_rel = self.err_call = None
        self.start_f = self.f_open
        self.ti, self.st = {}, {}
        self.pub_ack = self.create_publisher(Float64MultiArray, '/gripper/step_ack', 10)
        self.pub_ev = self.create_publisher(String, '/grasp_events', 10)
        self.create_subscription(Float64MultiArray, I.LAYOUT['task_input_topic'], self._on_ti, 10)
        self.create_subscription(Float64MultiArray, '/task/status', self._on_st, 10)
        self.get_logger().info(f'stepped grasp manager ready: world={self.world} object={self.obj} tol={self.tol * 1e3:.1f} mm')

    # ---- inputs ---------------------------------------------------------------------------------------------------
    def _on_ti(self, m):
        s, x = I.unpack_task_input(list(m.data))
        self.ti[int(s['k'])] = (s, x)
        self._try(int(s['k']))

    def _on_st(self, m):
        self.st[int(m.data[0])] = list(m.data)
        self._try(int(m.data[0]))

    def _try(self, k):
        if k in self.ti and k in self.st:
            s, x = self.ti.pop(k)
            st = self.st.pop(k)
            for old in [j for j in self.ti if j < k]:
                self.ti.pop(old)
            for old in [j for j in self.st if j < k]:
                self.st.pop(old)
            self._step(k, s['t'], x, int(st[8]) if len(st) > 8 else 0)

    # ---- gz side (sim paused, blocking is fine) ---------------------------------------------------------------------
    def _gz_node(self):
        from gz.transport13 import Node as GzNode
        from gz.msgs10.empty_pb2 import Empty as GzEmpty
        from gz.msgs10.stringmsg_pb2 import StringMsg
        if self._gz is None:
            self._gz = GzNode()
            self._gz.subscribe(StringMsg, f'/motm/grasp/{self.obj}/state', lambda m: setattr(self, 'gz_state', m.data))
            self._pub_att = self._gz.advertise(f'/motm/grasp/{self.obj}/attach', GzEmpty)
            self._pub_det = self._gz.advertise(f'/motm/grasp/{self.obj}/detach', GzEmpty)
            self._GzEmpty = GzEmpty
            time.sleep(0.5)
        return self._gz

    def _wait_state(self, want):
        end = time.monotonic() + self.attach_timeout
        while self.gz_state != want and time.monotonic() < end:
            time.sleep(0.002)
        return self.gz_state == want

    def _attach(self):
        self._gz_node()
        self.gz_state = None
        if not self.plugin_added:
            ok, note = self._gz_add_plugin(self.obj)
            if not ok:
                return False, note
            self.plugin_added = True
        else:
            self._pub_att.publish(self._GzEmpty())
        return (True, 'attached') if self._wait_state('attached') else (False, 'DetachableJoint never reported "attached"')

    def _detach(self):
        self._gz_node()
        self.gz_state = None
        self._pub_det.publish(self._GzEmpty())
        return self._wait_state('detached')

    # ---- per-step logic ---------------------------------------------------------------------------------------------
    def _err(self, x):
        return tcp_object_error((x['truth_tcp_x'], x['truth_tcp_y'], x['truth_tcp_z']), (x['truth_obj_x'], x['truth_obj_y'], x['truth_obj_z']))

    def _event(self, d):
        self.pub_ev.publish(String(data=json.dumps(d, separators=(',', ':'))))
        self.get_logger().info('event ' + json.dumps(d, separators=(',', ':')))

    def _step(self, k, t, x, cmd):
        ev, err_mm, fingers = 0, 0.0, float('nan')
        E = I.GRIPPER_EVENT
        if cmd == 1 and self.mode == 'idle':
            self.mode, self.t_call, self.err_call, self.start_f = 'closing', t, self._err(x), self.f_cur
        elif cmd == 2 and self.mode in ('holding', 'rejected', 'closing', 'idle'):
            was = self.mode == 'holding'
            if was:
                self._detach()
            self.err_rel = self._err(x)
            self.mode, self.t_rel, self.start_f, self.was_holding = 'opening', t, self.f_cur, was
            self._event(release_event(self.obj if was else None, t, self.err_rel, t, was))
        if self.mode == 'closing':
            s = min(1.0, (t - self.t_call) / self.t_close + 1e-9)
            fingers = self.start_f + (self.f_closed - self.start_f) * s
            if s >= 1.0:
                err = self._err(x)
                ok = grasp_ok(err, self.tol)
                note = ''
                if ok:
                    ok, note = self._attach()
                self.mode = 'holding' if ok else 'rejected'
                ev, err_mm = (E['grasp_ok'] if ok else E['grasp_rejected']), err * 1e3
                self._event(grasp_event(self.obj, self.t_call, self.err_call, t, err, self.tol, self.t_close, ok, ok, note))
        elif self.mode == 'opening':
            s = min(1.0, (t - self.t_rel) / self.t_open + 1e-9)
            fingers = self.start_f + (self.f_open - self.start_f) * s
            if s >= 1.0:
                self.mode, ev = 'idle', E['release_done']
        if fingers == fingers:
            self.f_cur = fingers
        self.pub_ack.publish(Float64MultiArray(data=[float(k), fingers, fingers, float(ev), float(err_mm)]))


def main():
    rclpy.init()
    node = SteppedGrasp()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    import os
    os._exit(0)        # the gz-transport threads would keep the process alive after Ctrl-C
