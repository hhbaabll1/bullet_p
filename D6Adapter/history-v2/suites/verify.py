"""Run unmodified historical test binaries and retain their native diagnostics."""
import csv
import io
import math
from pathlib import Path
import re
import subprocess
import sys


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def sdk(root, name, program, *args):
    run = subprocess.run([program, *args], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    (root / (name + '.out')).write_bytes(run.stdout)
    (root / (name + '.err')).write_bytes(run.stderr)
    sys.stdout.buffer.write(run.stdout)
    sys.stderr.buffer.write(run.stderr)
    if run.returncode:
        raise SystemExit(run.returncode if run.returncode > 0 else 128 - run.returncode)
    # A misspelled --part may return 0 and run no checks in the original driver.
    status = re.findall(rb'checks=(\d+) failures=(\d+)', run.stderr)
    check(len(status) == 1 and int(status[0][0]) > 0 and int(status[0][1]) == 0,
          f'{name} did not report successful nonempty checks. Observed {status!r}')


def drive(root, program):
    modes = {'pgs': None, 'mlcp-pgs': 'btSolveProjectedGaussSeidel',
             'mlcp-newton': 'btSemismoothNewtonSolver'}
    traces, settings = {}, {}
    # Original Compare-PgsModes and Verify-NewtonIterations run each mode twice.
    for mode, backend in modes.items():
        runs = []
        for rep in (1, 2):
            p = subprocess.run([program, '--baseline-csv', '--solver=' + mode],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            prefix = root / f'{mode}-run{rep}'
            prefix.with_suffix('.csv').write_bytes(p.stdout)
            prefix.with_suffix('.log').write_bytes(p.stderr)
            check(p.returncode == 0, f'{mode} failed, rc={p.returncode}')
            runs.append((p.stdout, p.stderr))
        check(runs[0] == runs[1], f'{mode} nonrepeatable trajectory or diagnostics')
        body, log = runs[0]
        rows = traces[mode] = list(csv.DictReader(io.StringIO(body.decode())))
        check(len(rows) == 120, f'{mode} unexpected run length {len(rows)}')
        info = settings[mode] = dict(line.split('=', 1) for line in log.decode().splitlines() if '=' in line)
        check(info['btScalar_bytes'] == '4' and info['steps'] == '120', mode + ' precision/time')
        if not backend:
            check(info['solver'] == 'btSequentialImpulseConstraintSolver', mode + ' solver')
            continue
        check(info['solver'] == 'btMLCPSolver' and info['mlcp_backend'] == backend, mode + ' backend')
        for key, value in settings['pgs'].items():
            if key != 'solver':
                check(info[key] == value, f'{mode} mismatched setting {key}')
        check(info['mlcp_backend_calls'] == '240' and info['mlcp_max_rows'] == '1'
              and info['mlcp_fallbacks'] == '0', mode + ' backend dispatch')
        if mode == 'mlcp-newton':
            check(info['newton_successful_calls'] == '240' and info['newton_failed_calls'] == '0',
                  'Newton success count')
            iterations = int(info['newton_total_iterations'])
            check(0 < iterations <= 2400 and int(info['newton_total_line_search_iterations']) >= iterations,
                  'Newton did not iterate normally')
    for reference, candidate in (('pgs', 'mlcp-pgs'), ('mlcp-pgs', 'mlcp-newton')):
        peak = 0.0
        for step, (a, b) in enumerate(zip(traces[reference], traces[candidate]), 1):
            check(int(a['step']) == int(b['step']) == step and a['time_seconds'] == b['time_seconds'],
                  f'time mismatch {step}')
            for key in a:
                if key in ('step', 'time_seconds'):
                    continue
                x, y = float(a[key]), float(b[key])
                check(math.isfinite(x) and math.isfinite(y), f'nonfinite {key} at {step}')
                if key not in ('position_x', 'velocity_x'):
                    check(x == y == 0, f'off-axis {key} at {step}')
                peak = max(peak, abs(x-y))
                check(abs(x-y) <= 1e-5 + 1e-6 * max(abs(x), abs(y)),
                      f'{reference} vs {candidate} {key} at {step} {x} vs {y}')
        print(f'DRIVE PASS {reference} {candidate} repeats=2 steps=120 calls=240 fallback=0 max={peak:.10g}')


if __name__ == '__main__':
    command, output, *args = sys.argv[1:]
    {'sdk': sdk, 'drive': drive}[command](Path(output), *args)
