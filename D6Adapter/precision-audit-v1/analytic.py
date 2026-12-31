"""Independent single-axis arithmetic model, not a solver trace. Python 3.10+.

Run python3 -B analytic.py W R with existing build and result directories.
Compare the first load-bearing frames in a frozen, unmodified step 21 export.
An optional D6_ANALYTIC_FROZEN directory selects the same export offline.
"""
from fractions import Fraction as Q
from pathlib import Path
import csv
import hashlib
import json
import os
import sys

DEFAULT = '/home/ai/wangky/physics/D6Adapter/results/d6-external-v2-step21-20261219-0428/numeric'
# Initial x of A is zero. B starts the active limit frame exactly at x = 1/16.
# Inputs from tests/final_cases.hpp: no loads, angular motion, warm start or CFM.
SCENES = {'lock_x_pair': (1, -1, 2, Q(0)), 'limit_pair': (9, 0, 1, Q(1, 16))}
MASSES = {'base': (2, 1), 'swapped': (1, 2), 'equal1': (1, 1), 'equal2': (2, 2)}
REFS = {'source': 'F32', 'float': 'F32', 'double': 'mixed'}
FIELDS = ['position_rhs', 'velocity_rhs', 'position_total', 'velocity_total', 'xa', 'xb', 'va', 'vb']
DT = Q(1, 128)


def binary(x, bits):
    """Round a rational directly, nearest-even. These controls only use normals and zero."""
    if not bits or not x:
        return x
    p, emin, emax = {32: (24, -126, 127), 64: (53, -1022, 1023)}[bits]
    y = abs(x)
    exponent = y.numerator.bit_length() - y.denominator.bit_length()
    if y < Q(2) ** exponent:
        exponent -= 1
    if not emin <= exponent <= emax:
        raise ArithmeticError((x, bits))
    unit = Q(2) ** (exponent - p + 1)
    return (1 if x > 0 else -1) * round(y / unit) * unit


def predict(scene, masses, model, substitute=None, stored=False):
    """Compute one active row. Single substitutions round just the selected result."""
    frame, va0, vb0, xb0 = SCENES[scene]
    ma, mb = MASSES[masses]
    abits, pbits = {'F32': (32, 32), 'mixed': (64, 32), 'F64': (64, 64), 'exact': (0, 0)}[model]
    events, sweeps = [], []
    phase = 'prep'

    def op(name, value, bits=None):
        b = abits if bits is None else bits
        if substitute and substitute[0] in ('all', phase) and substitute[1] == name:
            b = substitute[2]
        y = binary(value, b)
        events.append((phase, name, b, value, y))
        return y

    ia = op('ia', Q(1, ma))
    ib = op('ib', Q(1, mb))
    response = op('response', ia + ib)
    r = op('coefficient_response', response, pbits)
    inv = op('inverse_diagonal', 1 / r, pbits)
    closing = op('closing_speed', Q(vb0 - va0), pbits)
    rhs = op('rhs', closing * inv, pbits)
    total = dva = dvb = Q(0)
    # +X on A, -X on B. Position and velocity RHS agree on these first active frames.
    # The second (opposite) limit row is inactive. Check that invariant in the CSV.
    for phase in ('P1', 'P2', 'P3', 'P4', 'V1'):
        prev = total
        a = op('dot_a', dva)
        b = op('dot_b', -dvb)
        value = op('rhs_cfm', rhs - prev * 0)
        project_a = op('project_a', a * inv)
        rem = op('subtract_a', value - project_a)
        project_b = op('project_b', b * inv)
        raw = op('subtract_b', rem - project_b)
        candidate = op('candidate', prev + raw)
        total = max(candidate, Q(0)) if scene == 'limit_pair' else candidate
        delta = op('stored_delta', total - prev)
        applied = delta if stored or total != candidate else raw
        dva = op('accumulate_a', dva + op('apply_a', ia * applied))
        dvb = op('accumulate_b', dvb + op('apply_b', -ib * applied))
        sweeps.append(dict(phase=phase, previous=prev, dot_a=a, dot_b=b, project_a=project_a,
                           remaining=rem, project_b=project_b, raw=raw, total=total,
                           stored_delta=delta, applied=applied, dva=dva, dvb=dvb))
        if phase == 'P4':
            position_total = total
            pa = op('motion_a', va0 + dva)
            pb = op('motion_b', vb0 + dvb)
    phase = 'write'
    va = op('velocity_a', va0 + dva)
    vb = op('velocity_b', vb0 + dvb)
    xa = op('position_a', DT * pa)
    xb = op('position_b', xb0 + op('advance_b', DT * pb))
    result = dict(zip(FIELDS, [rhs, rhs, position_total, total, xa, xb, va, vb]))
    return result, events, sweeps


def physical(scene, masses):
    # Closed-form momentum conservation and zero normal speed after the constraint.
    _, va0, vb0, xb0 = SCENES[scene]
    ma, mb = MASSES[masses]
    v = Q(ma * va0 + mb * vb0, ma + mb)
    impulse = ma * (v - va0)
    assert impulse == mb * (vb0 - v) and impulse > 0
    return dict(zip(FIELDS, [impulse] * 4 + [v * DT, xb0 + v * DT, v, v]))


def frozen(root, scene, reference):
    frame = SCENES[scene][0]
    def select(name):
        with (root / (reference + name)).open(newline='') as f:
            for row in csv.reader(f):
                if name == '.csv':
                    if row[0] != ('source' if reference == 'source' else 'v2_phase'):
                        continue
                    row = row[1:]
                if row[0] == scene and int(row[1]) == frame:
                    yield list(map(float, row[2:]))
    rows = sorted(select('.phase.csv'))
    bodies = sorted(select('.csv'))
    assert len(rows) == (1 if scene == 'lock_x_pair' else 2)
    assert rows[0][0] == 0 and [x[0] for x in bodies] == [0, 1]
    if len(rows) == 2:
        assert rows[1][0] == 1 and rows[1][3:5] == [0, 0]
    return dict(zip(FIELDS, rows[0][1:5] + [b[1] for b in bodies] + [b[4] for b in bodies]))


def show(x):
    return format(float(x), '.17g') if isinstance(x, Q) else x


def emit(out, name, rows):
    with (out / (name + '.csv')).open('x', newline='', encoding='utf8') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        for r in rows:
            writer.writerow({k: show(v) for k, v in r.items()})


def run(root, out):
    out.mkdir()
    first = {}
    ops, records, solutions, comparisons, swaps = [], [], [], [], []
    for scene, (frame, *_) in SCENES.items():
        for masses, (ma, mb) in MASSES.items():
            key = dict(scene=scene, frame=frame, masses=masses, ma=ma, mb=mb)
            target = physical(scene, masses)
            prediction = {}
            for model in ('F32', 'mixed', 'F64', 'exact'):
                result, events, sweeps = predict(scene, masses, model)
                prediction[model] = (result, events)
                if model == 'exact' or masses.startswith('equal'):
                    assert result == target
                k = dict(key, model=model)
                solutions.append(dict(k, **result, exact_impulse=str(target['velocity_total']),
                                      exact_velocity=str(target['va']), exact_xa=str(target['xa']),
                                      exact_xb=str(target['xb']),
                                      impulse_error=abs(result['velocity_total'] - target['velocity_total']),
                                      velocity_residual=abs(result['vb'] - result['va']),
                                      momentum_error=abs(ma * result['va'] + mb * result['vb']
                                                         - (ma + mb) * target['va'])))
                for phase, name, bits, x, y in events:
                    ops.append(dict(k, phase=phase, operation=name, precision=bits,
                                    unrounded=str(x), rounded=str(y), decimal=y,
                                    hex=float(y).hex() if bits else 'rational'))
                records.extend(dict(k, **row) for row in sweeps)
            for ref, model in REFS.items():
                if masses != 'base':
                    continue
                actual = frozen(root, scene, ref)
                for field in FIELDS:
                    got = prediction[model][0][field]
                    comparisons.append(dict(key, reference=ref, model=model, field=field,
                                            predicted=got, frozen=actual[field],
                                            equal=int(got == Q(actual[field]))))
            a, b = prediction['F32'][1], prediction['mixed'][1]
            first_diff = None
            for left, right in zip(a, b, strict=True):
                assert left[:2] == right[:2]
                if left[-1] != right[-1]:
                    first_diff = dict(phase=left[0], operation=left[1], F32=float(left[-1]),
                                      mixed=float(right[-1]), before_rounding_equal=left[-2] == right[-2])
                    break
            first[scene + '/' + masses] = first_diff
            if masses != 'base':
                continue
            assert (first_diff['phase'], first_diff['operation']) == (
                'P2', 'subtract_a' if scene == 'lock_x_pair' else 'project_a')
            # Isolate every single rounding site. Then change all visits to a named site.
            # The inputs remain those of the counterfactual path. There is no forced state sync.
            for base, alt in [('F32', 64), ('mixed', 32)]:
                original, events = prediction[base]
                names = list(dict.fromkeys((p, n) for p, n, bits, _, _ in events if bits != alt))
                names += [('all', n) for n in sorted({n for _, n in names})]
                for phase, name in names + [('all', 'use_stored_delta')]:
                    trial, _, sw = predict(scene, masses, base, (phase, name, alt),
                                           stored=name == 'use_stored_delta')
                    flips = [f for f in FIELDS if trial[f] != original[f]]
                    swaps.append(dict(key, baseline=base, at=phase, operation=name,
                                      alternate_bits=alt if name != 'use_stored_delta' else 0,
                                      changed_fields=' '.join(flips), p2_raw=sw[1]['raw'], **trial))
    emit(out, 'operations', ops)
    emit(out, 'sweeps', records)
    emit(out, 'controls', solutions)
    emit(out, 'frozen', comparisons)
    emit(out, 'substitutions', swaps)
    hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
              for ref in REFS for s in ('.csv', '.phase.csv') for p in [root / (ref + s)]}
    summary = dict(scope='Independent rational predictions for one active row at onset only. No solver executed.',
                   models={'F32': '32-bit preparation and arithmetic',
                           'mixed': '32-bit coefficient preparation, 64-bit row and state arithmetic',
                           'F64': 'hypothetical 64-bit preparation and arithmetic',
                           'exact': 'rational; cross-checked with momentum conservation'},
                   first_different_rounded_result=first, frozen_inputs=hashes,
                   controls=len(solutions), compared_fields=len(comparisons),
                   equal_fields=sum(x['equal'] for x in comparisons), substitutions=len(swaps),
                   operations=len(ops), sweeps=len(records))
    (out / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf8')
    print(json.dumps(summary))
    assert len(comparisons) == summary['equal_fields'] == 48


if __name__ == '__main__':
    if not __debug__:
        raise SystemExit('Run without -O')
    build, results = map(Path, sys.argv[1:])
    assert build.is_dir() and results.is_dir()
    run(Path(os.environ.get('D6_ANALYTIC_FROZEN', DEFAULT)), results / 'analytic')
