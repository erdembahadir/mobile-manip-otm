#!/usr/bin/env python3
"""Generate everything derived from config/interface_layout.yaml:
     matlab/motm_interface_layout.m     (struct with 1-based indices, names, units, frames, enums)
     docs/interface.md                  (the tables between the GENERATED markers)
Run from anywhere:  python3 src/motm_task/scripts/gen_interface_layout.py
"""
import os
import re

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
YAML = os.path.join(HERE, '..', 'config', 'interface_layout.yaml')
MFILE = os.path.join(WS, 'matlab', 'motm_interface_layout.m')
DOC = os.path.join(WS, 'docs', 'interface.md')
BEGIN, END = '<!-- BEGIN GENERATED (gen_interface_layout.py) -->', '<!-- END GENERATED -->'


def cellstr(items):
    return '{' + ', '.join("'" + str(i).replace("'", "''") + "'" for i in items) + '}'


def gen_matlab(L):
    out = ['function L = motm_interface_layout()',
           '%%MOTM_INTERFACE_LAYOUT  Controller <-> ROS interface layout (version %d).' % L['version'],
           '%   GENERATED from src/motm_task/config/interface_layout.yaml by gen_interface_layout.py -- DO NOT EDIT.',
           '%   L.state / L.cmd: .n, .names, .units, .frames, .idx (struct name -> 1-based MATLAB index);',
           '%   L.enums.phase / L.enums.gripper_state: struct name -> value.',
           'L.version = %d;' % L['version'],
           "L.state_topic = '%s';" % L['state_topic'],
           "L.cmd_topic = '%s';" % L['cmd_topic']]
    for key in ('state', 'cmd'):
        ent = L[key]
        out.append('L.%s.n = %d;' % (key, len(ent)))
        for fld in ('name', 'unit', 'frame'):
            out.append('L.%s.%ss = %s;' % (key, fld, cellstr([e[fld] for e in ent])))
        out.append('L.%s.idx = struct(%s);' % (key, ', '.join("'%s', %d" % (e['name'], i + 1) for i, e in enumerate(ent))))
    for en, d in L['enums'].items():
        out.append('L.enums.%s = struct(%s);' % (en, ', '.join("'%s', %d" % (k, v) for k, v in d.items())))
    out.append('end')
    return '\n'.join(out) + '\n'


def table(ent):
    rows = ['| idx (0-based / MATLAB) | name | unit | frame | description |', '|---|---|---|---|---|']
    for i, e in enumerate(ent):
        rows.append('| %d / %d | `%s` | %s | %s | %s |' % (i, i + 1, e['name'], e['unit'], e['frame'], e['desc']))
    return '\n'.join(rows)


def gen_doc_block(L):
    enums = '\n'.join('- `%s`: %s' % (k, ', '.join('%d = %s' % (v, n) for n, v in d.items())) for k, d in L['enums'].items())
    return '\n'.join([
        BEGIN,
        '### Layout version %d' % L['version'], '',
        '#### State: ROS -> controller, `%s` (`%s`, %d elements)' % (L['state_topic'], L['msg_type'], len(L['state'])), '',
        table(L['state']), '',
        '#### Command: controller -> ROS, `%s` (`%s`, %d elements)' % (L['cmd_topic'], L['msg_type'], len(L['cmd'])), '',
        table(L['cmd']), '',
        '#### Task input (referee nodes only): `%s` = state vector (%d) + these %d fields' % (L['task_input_topic'], len(L['state']), len(L['task_input_extra'])), '',
        table(L['task_input_extra']), '',
        '#### Enumerations', '', enums, '',
        END])


def main():
    with open(YAML) as f:
        L = yaml.safe_load(f)
    os.makedirs(os.path.dirname(MFILE), exist_ok=True)
    with open(MFILE, 'w') as f:
        f.write(gen_matlab(L))
    os.makedirs(os.path.dirname(DOC), exist_ok=True)
    block = gen_doc_block(L)
    if os.path.exists(DOC):
        txt = open(DOC).read()
        if BEGIN in txt:
            txt = re.sub(re.escape(BEGIN) + '.*?' + re.escape(END), lambda m: block, txt, flags=re.S)
        else:
            txt += '\n' + block + '\n'
    else:
        txt = '# Controller interface\n\n' + block + '\n'
    with open(DOC, 'w') as f:
        f.write(txt)
    print('wrote', MFILE, 'and', DOC)


if __name__ == '__main__':
    main()
