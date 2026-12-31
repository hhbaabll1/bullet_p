#!/usr/bin/env python3
"""Rebuild both unmodified pressure clients with a new SDK. No timing gate.

Usage: python3 -B matrix41.py /absolute/normal/install /absolute/new-results
Checks 96 workloads and 1/256 chain controls against the respective frozen
host traces (including the known FP64 discrepancies, not against each other).
"""
import csv
import gzip
import hashlib
import io
import json
import os
from pathlib import Path
import shlex
import subprocess as sp
import sys
import tempfile

A = Path('/home/ai/wangky/physics/D6Adapter')
STEP = 'd6-external-v2-step20-20261219-0346'
B = A/'build'/STEP/'release'
D = B/'pressure/bin/new'
F = A/'results'/STEP/'fixed/trials.csv'
P = A/'results'/STEP/'clean/pressure/trials.csv'
L = A/'results/d6-fp64-audit-01-03-20261219-1319/large'
PIN = {
    F: '43ac3e4adca987787ef4e0bd923532685a70672ddbff3abf1753645842f6e3da',
    P: '39ec2d8bd44811d8e69aef166c9f70f1237726a178fd6d2cf90c5e3f5a0ab046',
    L/'inputs.json': '0fb538221f107d5092c13961dd905b11150960053ab17f70020c133cac6e8191',
    L/'trials.csv': '85528e2c8519870f6bbde99a5d6c97279c62dda886840fedb0c538f8305a62f4',
    L/'frames.csv.gz': '5493e731d9f6876e37791e17cec36e77ac81ed9655ff7d30274fc7389c01ae6d',
}
ENGINES = ('float', 'double')
MODES = ('plain', 'observe', 'warm', 'restart')
COLUMNS = ('ready', 'pseeds', 'vseeds', 'nonzero', 'digest', 'state_sha256')


def sha(data):
    return hashlib.sha256(data).hexdigest()


def verify(pins):
    for f, digest in pins.items():
        if sha(f.read_bytes()) != digest:
            raise RuntimeError(f'Pinned input mismatch: {f}')


def read(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def baseline():
    verify(PIN)
    matrix = {(int(x['case']), x['engine']): x for x in read(F) if x['trial'] == '1'}
    pressure = {(int(x['joints']), x['engine']): x for x in read(P)}
    tests = [x for x in read(L/'trials.csv') if x['grid'] == '1' or x['pressure'] == '1']
    assert [int(x['case']) for x in tests] == list(range(96)) + [-1, -1]
    assert [x['joints'] for x in tests[-2:]] == ['1', '256']
    by_trial = {x['trial']: i for i, x in enumerate(tests)}
    frames, oracle = {}, {}
    with gzip.open(L/'frames.csv.gz', 'rt', newline='') as f:
        for x in csv.DictReader(f):
            if x['trial'] not in by_trial or x['engine'] not in ('base_float', 'base_double'):
                continue
            key = (by_trial[x['trial']], x['engine'][5:])
            values = frames.setdefault(key, [])
            assert int(x['frame']) == len(values) + 1
            values.append([x[k] for k in COLUMNS])
    for i, x in enumerate(tests):
        assert x['shift'] == '0'
        for e in ENGINES:
            old = (matrix[i, 'new_'+e] if i < 96 else pressure[int(x['joints']), 'new_'+e])
            expected = frames[i, e]
            assert len(expected) == 40 and expected[-1][-2] == old['checksum']
            if i < 96:
                assert all(x[k] == old[k] for k in ('topology', 'joints', 'scaled', 'preprocessing', 'mode'))
                assert sha(str([r[:4] for r in expected] * 5).encode()) == old['frame_seed_sha']
            oracle[i, e] = old
    return tests, oracle, frames


def build(sdk, tmp, run, engine, inputs):
    # Same pressure source as step 01-03. Substitute only the SDK paths and
    # redirect every compiler/linker output into this invocation's scratch dir.
    frozen = json.loads((L/'inputs.json').read_text())
    def pin(f):
        inputs[f] = frozen[str(f)]
        verify({f: inputs[f]})
        return f

    tag = 'matrix_' + engine
    target = 'CMakeFiles/' + tag + '.dir/'
    records = json.loads(pin(D/'compile_commands.json').read_text())
    record, = [q for q in records if target in q.get('command', '') or target in q.get('output', '')]
    cwd = Path(record['directory'])
    source = pin((cwd/record['file']).resolve(strict=True))
    command = list(record['arguments']) if 'arguments' in record else shlex.split(record['command'])
    old = str(B/'tree/install')
    cmd = [v.replace(old, str(sdk)) for v in command]
    assert '-c' in cmd and not set(cmd) & {'-MD', '-MMD', '-MF', '-save-temps'}
    assert str(sdk/'include') in cmd and str(sdk/'host/include') in cmd
    obj = tmp/(tag + '.o')
    out = tmp/tag
    oldobj = cmd[cmd.index('-o') + 1]
    cmd[cmd.index('-o') + 1] = str(obj)
    cmd[cmd.index(record['file'])] = str(source)
    link = shlex.split(pin(D/target/'link.txt').read_text())
    link = [v for v in link if not v.startswith('-Wl,--dependency-file')]
    link[link.index('-o') + 1] = str(out)
    j, = [i for i, v in enumerate(link) if v == oldobj or v.endswith(target+'matrix.cpp.o')]
    link[j] = str(obj)
    for k, v in enumerate(link):
        if v.endswith('.a') and not v.startswith('-'):
            path = Path(str((cwd/v).resolve(strict=True)).replace(old, str(sdk)))
            if sdk in path.parents:
                inputs[path] = sha(path.read_bytes())
            else:
                pin(path)
            link[k] = str(path)
    assert str(sdk/'lib'/('libD6BuildHost_'+engine+'.a')) in link
    assert str(sdk/'host/lib'/engine/'libBulletDynamics.a') in link
    assert not any(old in v or v.startswith('@') for v in cmd + link)
    run(cmd)
    run(link)
    return out


def main():
    if not __debug__:
        raise RuntimeError('Assertions required')
    os.umask(0o077)
    sdk, dest = [Path(x).resolve() for x in sys.argv[1:]]
    provider = (sdk/'lib/libD6Build.so.2').resolve(strict=True)
    assert sdk in provider.parents and sdk != B/'tree/install'
    dest.mkdir(exist_ok=True)
    if any(dest.iterdir()):
        raise RuntimeError(f'Output directory is not empty: {dest}')
    env = dict(os.environ, LC_ALL='C.UTF-8')
    for key in ('LD_LIBRARY_PATH', 'LD_PRELOAD', 'CPATH', 'CPLUS_INCLUDE_PATH', 'D6FP_SHIFT', 'D6FP_PROJECT'):
        env.pop(key, None)
    tests, oracle, frames = baseline()
    inputs = {**PIN, provider: sha(provider.read_bytes())}
    failed, records = [], []
    with tempfile.TemporaryDirectory(dir=dest) as folder, (dest/'commands.jsonl').open('x') as log:
        tmp = Path(folder)
        def run(args):
            cmd = list(map(str, args))
            a = sp.run(cmd, cwd=tmp, env=env, capture_output=True, text=True, timeout=180)
            print(json.dumps(dict(argv=cmd, rc=a.returncode, stderr=a.stderr[-2048:])), file=log, flush=True)
            if a.returncode:
                raise RuntimeError((cmd, a.returncode, a.stderr[-2048:]))
            return a.stdout

        programs = {e: build(sdk, tmp, run, e, inputs) for e in ENGINES}
        for i, x in enumerate(tests):
            n = int(x['joints'])
            stride = (25*n + 13) * 8
            for e, exe in programs.items():
                f = tmp/'state.bin'
                output = run([exe, 0, provider, '-', n, int(x['topology'] == 'chain'),
                              int(x['preprocessing'] == 'improved-slerp'), x['scaled'], MODES.index(x['mode']), 1, f])
                rows = list(csv.reader(io.StringIO(output)))[1:]
                data = f.read_bytes()
                f.unlink()
                assert len(rows) == 40 and len(data) == 40*stride
                actual = []
                for t, r in enumerate(rows):
                    assert len(r) == 8 and r[:2] == ['0', str(t+1)]
                    actual.append(r[3:] + [sha(data[t*stride:(t+1)*stride])])
                expected = frames[i, e]
                old = oracle[i, e]
                first = next((j+1 for j, (a, b) in enumerate(zip(actual, expected)) if a != b), 0)
                digest = sha(data)
                ok = not first and digest == old['trace_sha']
                rec = dict(case=i, kind='grid' if i < 96 else 'pressure', engine=e, joints=n, frames=40,
                           match=int(ok), first_drift=first, trace_sha=digest, expected_sha=old['trace_sha'],
                           checksum=actual[-1][-2], frozen_first_off=old['first_off'])
                records.append(rec)
                if not ok:
                    issue = dict(rec)
                    if first:
                        issue.update(actual=actual[first-1], expected=expected[first-1])
                    failed.append(issue)
                    print('DRIFT', issue, flush=True)
    assert len(records) == 196
    verify(inputs)
    with (dest/'trials.csv').open('x', newline='') as fp:
        w = csv.DictWriter(fp, fieldnames=list(records[0]))
        w.writeheader()
        w.writerows(records)
    with (dest/'inputs.sha256').open('x') as fp:
        for p, h in inputs.items():
            print(h, str(p), sep='  ', file=fp)
    summary = dict(grid_per_host=96, pressure_per_host=[1,256], engines=ENGINES, frames=40*len(records),
                   matched=len(records)-len(failed), failures=failed,
                   comparison='unchanged full-state trace, frame digests and seed counts vs frozen host; excludes timing')
    (dest/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    if failed:
        raise SystemExit(f'{len(failed)} changed trajectories')
    print('PASS', summary)


if __name__ == '__main__':
    main()
