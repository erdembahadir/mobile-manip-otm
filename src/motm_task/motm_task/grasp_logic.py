"""Grasp / release decision logic shared by grasp_manager (free-running, services) and stepped_grasp (lockstep), so that the
two implementations cannot diverge: the error definition, the tolerance check and the event records live only here."""
import math


def tcp_object_error(tcp_xyz, obj_xyz):
    """Grasp error [m]: Euclidean distance between the TCP and the object centre (both ground truth, world frame)."""
    return math.dist(tuple(tcp_xyz), tuple(obj_xyz))


def grasp_ok(err_m, tol_m):
    """The grasp is accepted (the object is attached) iff the error at the decision instant is within the tolerance."""
    return err_m <= tol_m


def _mm(x):
    return None if x is None else round(x * 1e3, 3)


def grasp_event(obj, t_call, err_call, t_decision, err_decision, tol, close_time, success, attached, note=''):
    return {'event': 'grasp', 'object': obj, 't_call': round(t_call, 4), 'err_call_mm': _mm(err_call), 't_decision': round(t_decision, 4),
            'err_decision_mm': _mm(err_decision), 'tolerance_mm': tol * 1e3, 'close_time_s': close_time,
            'success': bool(success), 'attached': bool(attached), 'note': note}


def release_event(obj, t_call, err, t_decision, was_holding, err_decision=None, **extra):
    """obj is None when nothing was held; err is the TCP-object error at the call/decision instant (None if unknown)."""
    d = {'event': 'release', 'object': obj, 't_call': round(t_call, 4), 'err_call_mm': _mm(err if was_holding else None),
         't_decision': round(t_decision, 4), 'err_decision_mm': _mm((err if err_decision is None else err_decision) if was_holding else None)}
    d.update(extra)
    d['detached'] = bool(was_holding)
    d['note'] = '' if was_holding else 'nothing held, fingers opened'
    return d
