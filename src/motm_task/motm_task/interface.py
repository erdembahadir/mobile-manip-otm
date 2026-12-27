"""Python access to config/interface_layout.yaml (the single source of truth for the controller interface)."""
import os

import yaml


def _layout_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('motm_task'), 'config', 'interface_layout.yaml')
        if os.path.exists(p):
            return p
    except Exception:
        pass
    return os.path.join(os.path.dirname(__file__), '..', 'config', 'interface_layout.yaml')


with open(_layout_path()) as _f:
    LAYOUT = yaml.safe_load(_f)

VERSION = int(LAYOUT['version'])
STATE_NAMES = [e['name'] for e in LAYOUT['state']]
CMD_NAMES = [e['name'] for e in LAYOUT['cmd']]
S = {n: i for i, n in enumerate(STATE_NAMES)}      # 0-based indices
C = {n: i for i, n in enumerate(CMD_NAMES)}
N_STATE, N_CMD = len(STATE_NAMES), len(CMD_NAMES)
TI_NAMES = [e['name'] for e in LAYOUT['task_input_extra']]
TI = {n: N_STATE + i for i, n in enumerate(TI_NAMES)}      # indices in the task_input vector (state first)
N_TI = N_STATE + len(TI_NAMES)
GRIPPER_EVENT = LAYOUT['enums']['gripper_event']
PHASE = LAYOUT['enums']['phase']
GRIPPER = LAYOUT['enums']['gripper_state']


def pack_state(**vals):
    """Float list in layout order; unspecified fields are 0. Unknown names raise."""
    v = [0.0] * N_STATE
    v[S['version']] = float(VERSION)
    for k, x in vals.items():
        v[S[k]] = float(x)
    return v


def unpack_state(data):
    return {n: data[i] for n, i in S.items()}


def unpack_cmd(data):
    if len(data) != N_CMD:
        raise ValueError(f'cmd has {len(data)} elements, expected {N_CMD}')
    return {n: data[i] for n, i in C.items()}


def unpack_task_input(data):
    """task_input vector -> (state dict, extra dict)"""
    if len(data) != N_TI:
        raise ValueError(f'task_input has {len(data)} elements, expected {N_TI}')
    return unpack_state(data[:N_STATE]), {n: data[i] for n, i in TI.items()}
