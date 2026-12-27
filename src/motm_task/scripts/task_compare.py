#!/usr/bin/env python3
"""Bit-for-bit comparison of two episodes (results of task_run_episode.sh): the whole state stream (sha256 of every state message), the
grasp/release events and the /task/result JSON (without the wall-clock fields).  usage: task_compare.py a.json b.json"""
import hashlib
import json
import struct
import sys

WALL = ('wall_step_ms_mean', 'wall_step_ms_max', 'state_republished')


def load(p):
    r = json.load(open(p))
    if r.get('lockstep'):
        for k in WALL:
            r['lockstep'].pop(k, None)
    meta = json.load(open(p + '.meta'))
    full = json.load(open(p + '.full'))
    end_k = r['lockstep']['end_k'] if r.get('lockstep') else len(full)
    h = hashlib.sha256()                  # every state of the episode (k <= the step that announced DONE/FAIL); the tail after it is not part of the episode
    for st in full:
        if st[1] <= end_k:
            h.update(struct.pack(f'<{len(st)}d', *st))
    meta['state_stream_sha256'], meta['n_states'] = h.hexdigest(), sum(1 for st in full if st[1] <= end_k)
    return r, meta


(a, ma), (b, mb) = load(sys.argv[1]), load(sys.argv[2])
ok = True
for name, x, y in (('state stream (sha256 of every state)', ma['state_stream_sha256'], mb['state_stream_sha256']),
                   ('number of states', ma['n_states'], mb['n_states']), ('grasp/release events', ma['events'], mb['events']),
                   ('/task/result', a, b)):
    same = x == y
    ok &= same
    print(f'{name:40s}', 'IDENTICAL' if same else f'DIFFERENT\n   {x}\n   {y}')
sys.exit(0 if ok else 1)
