#!/usr/bin/env python3
"""Rebuild the 40-frame pressure fixture with D6E_NATIVE and compare to direct FP32.
Usage: python3 -B fp5matrix.py /absolute/sdk/install /absolute/empty-results
0 = all physical tolerances and seed counts satisfied, 1 = measured differences,
2 = runner or fixture failure. No performance ranking.
"""
from pathlib import Path
import ast
import csv
import difflib
import gzip
import hashlib
import importlib.util
import io
import json
import math
import os
import subprocess as sp
import sys
import tempfile
import traceback

A = Path('/home/ai/wangky/physics/D6Adapter')
MATRIX = A/'precision-v2/matrix41.py'
AUDIT = A/'precision-audit-v1/large.py'
PIN = {
    MATRIX: 'c08bec3323039f6b03b790d266daed4d682228552acae27d9bf180c21c182452',
    AUDIT: 'ce679ab32c50840bdb0bd37becac334c0e3a14ed1662c60f4e3739319271bcae',
}
FIELDS = ('max_position', 'dangle', 'dv', 'domega', 'dimpulse')
TOL = dict(zip(FIELDS, (1e-5, 1e-5, 1e-4, 1e-4, 2e-5)))


def helpers():
    for file, sha in PIN.items():
        assert hashlib.sha256(file.read_bytes()).hexdigest() == sha, file
    spec = importlib.util.spec_from_file_location('d6_frozen_replay', MATRIX)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    # The frozen audit is an executable script. Select only its pure comparator.
    f, = [n for n in ast.parse(AUDIT.read_text()).body
          if isinstance(n, ast.FunctionDef) and n.name == 'compare']
    exports = {'math': math}
    exec(compile(ast.Module(body=[f], type_ignores=[]), str(AUDIT), 'exec'), exports)
    return m, exports['compare']


def prepare_client(original):
    src = original
    for before, after in (
        ('#include <d6x/host.hpp>', '#include <d6x/host.hpp>\n#include <d6e/host.h>'),
        ('D6KHostV2 k{};', 'D6KHostV2 k{};\n    D6EHostV2 e{};'),
        ('SUCCESS(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));',
         'SUCCESS(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));\n'
         '            SUCCESS(api.extension(session,D6E_EXT_HOST,D6X_ABI_V2,sizeof e,&e));'),
        ('a.k.create(a.session,w,&h,sizeof h,0,&id)',
         'a.e.create(a.session,w,&h,sizeof h,0,D6E_NATIVE,&id)'),
    ):
        assert src.count(before) == 1, before
        src = src.replace(before, after)
    return src


def main():
    if not __debug__:
        raise RuntimeError('Assertions required')
    os.umask(0o077)
    m, compare = helpers()
    sdk, dest = map(lambda p: Path(p).resolve(), sys.argv[1:])
    assert sdk != m.B/'tree/install'
    provider = (sdk/'lib/libD6Build.so.2').resolve(strict=True)
    assert sdk in provider.parents and (sdk/'include/d6e/host.h').is_file()
    dest.mkdir(exist_ok=True)
    if any(dest.iterdir()):
        raise RuntimeError(f'Destination must be empty: {dest}')
    cases, old, _ = m.baseline()
    trial = {x['trial']: i for i, x in enumerate(cases)}
    frames = [[] for x in cases]
    with gzip.open(m.L/'frames.csv.gz', 'rt', newline='') as f:
        for row in csv.DictReader(f):
            if row['trial'] in trial and row['engine'] == 'base_direct':
                ref = frames[trial[row['trial']]]
                assert int(row['frame']) == len(ref) + 1
                ref.append([row[k] for k in m.COLUMNS])
    assert all(len(seq) == 40 for seq in frames)
    frozen = json.loads((m.L/'inputs.json').read_text())
    direct = m.D/'matrix_direct'
    source = m.B/'pressure/source/matrix.cpp'
    inputs = {**PIN, **m.PIN, direct: frozen[str(direct)], source: frozen[str(source)],
              provider: m.sha(provider.read_bytes())}
    m.verify(inputs)
    env = dict(os.environ, LC_ALL='C.UTF-8')
    for name in ('LD_LIBRARY_PATH','LD_PRELOAD','CPATH','CPLUS_INCLUDE_PATH',
                 'D6FP_SHIFT','D6FP_PROJECT'):
        env.pop(name, None)
    original = source.read_text()
    patched = prepare_client(original)
    (dest/'driver.patch').write_text(''.join(difflib.unified_diff(
        original.splitlines(True), patched.splitlines(True), 'pressure/matrix.cpp', 'native/matrix.cpp')))
    rows = []
    with tempfile.TemporaryDirectory(dir=dest) as wd, (dest/'commands.jsonl').open('x') as log, \
            gzip.open(dest/'frames.csv.gz', 'xt', newline='') as out:
        tmp = Path(wd)
        client = tmp/'matrix.cpp'
        client.write_text(patched)
        detail = csv.writer(out)
        detail.writerow(['index','engine','frame', *m.COLUMNS])

        def run(args):
            cmd = list(map(str, args))
            if '-c' in cmd:
                assert cmd.count(str(source)) == 1
                cmd[cmd.index(str(source))] = str(client)
            proc = sp.run(cmd, cwd=tmp, env=env, capture_output=True, text=True, timeout=180)
            print(json.dumps(dict(argv=cmd, rc=proc.returncode, stderr=proc.stderr[-2048:])),
                  file=log, flush=True)
            if proc.returncode:
                raise RuntimeError((cmd, proc.returncode, proc.stderr[-2048:]))
            return proc.stdout

        exe = m.build(sdk, tmp, run, 'double', inputs)
        native_sha = m.sha(exe.read_bytes())
        for i, x in enumerate(cases):
            n = int(x['joints'])
            stride = (25*n+13)*8
            params = [n, int(x['topology']=='chain'), int(x['preprocessing']=='improved-slerp'),
                      x['scaled'], m.MODES.index(x['mode'])]
            pair = []
            for label, app, module in [('direct', direct, '-'), ('native', exe, provider)]:
                path = tmp/'state.bin'
                result = run([app, 0, module, '-', *params, 1, path])
                records = list(csv.reader(io.StringIO(result)))[1:]
                data = path.read_bytes()
                path.unlink()
                assert len(records)==40 and len(data)==40*stride
                assert all(map(math.isfinite, memoryview(data).cast('d')))
                sig = []
                for j, rec in enumerate(records):
                    assert len(rec)==8 and rec[:2]==['0', str(j+1)]
                    fingerprint = rec[3:] + [m.sha(data[j*stride:(j+1)*stride])]
                    if label == 'direct':
                        assert fingerprint == frames[i][j], (i, j+1, 'FP32 reference drift')
                    detail.writerow([i,label,j+1,*fingerprint])
                    sig.append(tuple(rec[3:]))
                pair.append((data, sig))
            metrics = compare(*pair, n)
            assert metrics['physical'] == int(all(metrics[k] <= t for k,t in TOL.items()))
            before = int(old[i,'double']['first_off'])
            rows.append(dict(index=i, **x, **metrics, legacy_first_off=before,
                             original_sha=m.sha(pair[0][0]), native_sha=m.sha(pair[1][0]),
                             unchanged_native=int(m.sha(pair[1][0]) == old[i,'double']['trace_sha'])))
    m.verify(inputs)
    assert len(rows) == 98 and sum(bool(x['legacy_first_off']) for x in rows[:96]) == 40
    with (dest/'trials.csv').open('x', newline='') as f:
        writer = csv.DictWriter(f, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    with (dest/'inputs.sha256').open('x') as f:
        for path,digest in inputs.items():
            print(digest, path, sep='  ', file=f)
    grid = rows[:96]
    outside = [x['index'] for x in grid if not x['physical']]
    drift = [x['index'] for x in rows if not x['seed_match']]
    ok = all(x['physical'] and x['seed_match'] for x in rows)
    summary = dict(accepted=ok, mode='D6E_NATIVE', original='direct FP32', tolerances=TOL,
                   grid_passed=96-len(outside), grid_total=96, grid_outside=outside,
                   recovered=[x['index'] for x in grid if x['legacy_first_off'] and x['physical']],
                   newly_outside=[x['index'] for x in grid if not x['legacy_first_off'] and not x['physical']],
                   outside_by_field={k:sum(x[k]>t for x in grid) for k,t in TOL.items()},
                   maxima={k:max(x[k] for x in grid) for k in FIELDS}, seed_mismatch_indices=drift,
                   pressure=rows[96:], frames_per_engine=len(rows)*40, native_binary_sha=native_sha,
                   native_client_sha=m.sha(patched.encode()), reference_frame_checks=len(rows)*40)
    (dest/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    print('within tolerance' if ok else 'outside tolerance', 'grid',96-len(outside),'/ 96',
          'pressure',[(x['joints'],x['physical']) for x in rows[96:]],'seed drift',drift)
    return int(not ok)


if __name__ == '__main__':
    try:
        result = main()
    except Exception:
        traceback.print_exc()
        result = 2
    raise SystemExit(result)

