#!/usr/bin/env python3
"""Retain fresh sidecars, verify their framing, exercise independent readers."""
import itertools
import json
from pathlib import Path
import re
import struct
import subprocess
import sys
import zlib

if not __debug__:
    raise SystemExit('Run without -O')
root = Path(__file__).resolve().parents[1]
tag = sys.argv[1]
assert re.fullmatch('step13-[A-Za-z0-9_-]+', tag)
w, r = root/'build'/tag, root/'results'/tag
assert w == w.resolve() and r == r.resolve()
dest = r/'state'
dest.mkdir()
plugin = w/'install/prep/lib/libD6Prep.so.1.0.0'
summary = {}
revision = b'c5565bdba89be4ca04ba24e51b066f710b6dd704'


def inspect(data, width):
    magic, version, size, abi, scalar, rev, n, crc = struct.unpack('<8sIIII40sII', data[:72])
    assert (magic, version, size, abi, scalar, rev) == (b'D6WIRE01', 1, width, 65536, 4, revision)
    assert n == len(data)-72 and crc == zlib.crc32(data[72:])
    return struct.unpack_from('<IIII', data, 72)


def run(m, exe, *args, reject=False):
    result = subprocess.run([w/m/exe, plugin, *args], capture_output=True, text=True)
    text = result.stdout + result.stderr
    with (dest/m/'run.log').open('a') as log:
        log.write(f'{exe} {args} rc={result.returncode}\n{text}')
    assert result.returncode == int(reject), (m, exe, args, result.returncode, text)
    if reject:
        assert 'checkpoint_read' not in text
    return text


for m, width in [('float', 4), ('double', 8)]:
    p = dest/m
    p.mkdir()
    life = run(m, 'lifecycle')
    assert 'lifecycle PASS configurations=4 scenarios=20 break_events=8' in life
    text = run(m, 'checkpoint', p/'plain')
    trials = re.findall(r'checkpoint (\w+) (\w+) trial=(\w+) sequence=\d+ replay=8 PASS file=', text)
    assert sorted(trials) == sorted(itertools.product(['connector', 'referenced'], ['PGS', 'TGS'],
                                   ['positive', 'negative', 'disabled', 'asleep', 'broken']))
    plain = list(p.glob('plain.*'))
    assert len(plain) == 20
    for f in plain:
        assert inspect(f.read_bytes(), width)[1:3] == (1, 0)
    assert 'archives=4 sleep=2 retained=2 replay=32' in run(m, 'runtime_checkpoint', p/'runtime')
    rt = list(p.glob('runtime.runtime.*'))
    assert len(rt) == 4
    for f in rt:
        assert inspect(f.read_bytes(), width) == (1, 1, 0, 0)
    for kind, title in [('Gear', 'Gear'), ('Rack', 'RackAndPinion')]:
        log = run(m, 'restore_coupling', kind, p/kind)
        lines = re.findall(r'restore_coupling (\w+) start=(PGS|TGS) sign=(-?1) gap=(\S+) '
                           r'replay=24 switches=2 rollback=1 native=(\d) PASS file=(.*)', log)
        assert sorted((t, b, int(s)) for t, b, s, *_ in lines) == sorted(
            itertools.product([title], ['PGS', 'TGS'], [1, -1]))
        for _, _, sign, gap, native, name in lines:
            assert int(native) == int(sign == '-1') and abs(int(sign)*float(gap)-1/32) < 2e-5
            for suffix in ('', '.invalid'):
                assert inspect(Path(name+suffix).read_bytes(), width) == (2, 2, 1, int(native))
    sample = p/'motor.d6'
    assert 'history=4 vx=0.5' in run(m, 'checkpoint_example', 'write', sample)
    original = sample.read_bytes()
    assert inspect(original, width) == (1, 1, 0, 0)
    run(m, 'checkpoint_example', 'write', sample)
    assert sample.read_bytes() == original
    assert 'history=8 coldFeedback=0 vx=1' in run(m, 'checkpoint_example', 'read', sample)
    cases = {'truncated': original[:-1], 'trailing': original+b'X'}
    for reason, pos in [('magic', 0), ('version', 8), ('abi', 16), ('revision', 24), ('crc', -1)]:
        damaged = bytearray(original)
        damaged[pos] ^= 1
        cases[reason] = damaged
    for reason, value in [('noBodies', 0), ('tooMany', 65537)]:
        damaged = bytearray(original)
        struct.pack_into('<I', damaged, 72, value)
        struct.pack_into('<I', damaged, 68, zlib.crc32(damaged[72:]))
        cases[reason] = damaged
    for reason, data in cases.items():
        path = p/(reason+'.bad')
        path.write_bytes(data)
        run(m, 'checkpoint_example', 'read', path, reject=True)
    summary[m] = dict(lifecycle=20, break_events=8, joint_files=len(plain), runtime_files=len(rt),
                      gear=4, rack=4, replay_steps=8*(len(plain)+len(rt))+24*8, rollbacks=8,
                      mixed=4, separate_process=True, malformed_rejected=len(cases))
for m, other in [('float', 'double'), ('double', 'float')]:
    run(m, 'checkpoint_example', 'read', dest/other/'motor.d6', reject=True)
    summary[m]['wrong_precision_rejected'] = True
    print('PASS', m, json.dumps(summary[m], sort_keys=True))
(dest/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
