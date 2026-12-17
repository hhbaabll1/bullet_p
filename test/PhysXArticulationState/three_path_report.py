#!/usr/bin/env python3
"""Record the three CPU paths in a fresh directory and check independent replays."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile


def require(value, message):
    if not value:
        raise RuntimeError(message)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(command, log):
    with log.open('x') as output:
        subprocess.run([str(x) for x in command], stdout=output,
                       stderr=subprocess.STDOUT, check=True)


def read_trace(path, routes, case):
    result = {key: [] for key in routes}
    with path.open(newline='') as stream:
        for row in csv.DictReader(stream):
            key = row['route']
            require(None not in row and row['scene'] == case and key in result, 'unexpected row')
            require(int(row['frame']) == len(result[key]), 'missing or repeated frame')
            for name, value in row.items():
                if name in ('scene', 'route'):
                    continue
                if value == '' and key == 'sdk' and name in (
                        'tangent', 'twist', 'bullet_joint', 'bullet_contact', 'rigid', 'extended',
                        'normal_rows', 'friction_rows', 'twist_rows', 'fallback', 'sweeps',
                        'pos', 'vel', 'islands', 'internal', 'joint_sweeps', 'contact_sweeps', 'anchors', 'reused'):
                    continue
                require(value and math.isfinite(float(value)), 'invalid field ' + name)
            require(float(row['time']) == (len(result[key])+1) * float(row['dt']), 'step mismatch')
            result[key].append(row)
    return result


def table(path, rows):
    with path.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def analyze(binary_dir, destination, cases):
    destination.mkdir(parents=True, exist_ok=False)
    project = binary_dir / 'Test_PhysXThreePath'
    native = binary_dir / 'Test_PhysXArticulationStateNative'
    route_rows, metrics, manifest, misses = [], [], {}, []
    for name in cases:
        trace = destination / (name + '.csv')
        log = destination / (name + '.log')
        run([native, 'three_' + name, trace], log)
        rows = read_trace(trace, ['mixed', 'full', 'sdk'], name)
        # Start separate processes. The standalone runner has no PhysX adapter.
        with tempfile.TemporaryDirectory(dir=destination) as check:
            second = Path(check) / 'replay.csv'
            plain = Path(check) / 'standalone.csv'
            run([native, 'three_' + name, second], Path(check) / 'replay.log')
            require(sha(trace) == sha(second), name + ' replay mismatch')
            run([project, name, plain], Path(check) / 'standalone.log')
            other = read_trace(plain, ['mixed', 'full'], name)
            for key in other:
                require(rows[key] == other[key], name + ' standalone mismatch ' + key)
        manifest[name] = sha(trace)
        inputs = ('frame', 'time', 'load', 'dt', 'position_iters', 'velocity_iters')
        baseline = [tuple(row[k] for k in inputs) for row in rows['sdk']]
        for key, data in rows.items():
            require([tuple(row[k] for k in inputs) for row in data] == baseline,
                    name + ' physical input differs ' + key)
            def total(field):
                return math.fsum(float(r[field]) for r in data)
            impulse = total('wall_n')
            wall = [int(r['frame']) for r in data if float(r['wall_n']) > 1e-6]
            require(wall and impulse > 0, name + ' missing wall response')
            row = dict(scene=name, route=key, frames=len(data), first=wall[0], loaded=len(wall),
                       wall=impulse, link=total('link_n'), bridge=total('bridge'), family=total('family'),
                       coupling=total('coupling'), end_q=float(data[-1]['q0']), end_v=float(data[-1]['qd0']))
            if key != 'sdk':
                for field in ('bullet_joint','bullet_contact','rigid','extended','internal','normal_rows',
                              'friction_rows','twist_rows','fallback','joint_sweeps','contact_sweeps'):
                    row[field] = int(total(field))
                require(not row['fallback'], 'unexpected contact fallback')
                if key == 'full':
                    require(not row['bullet_joint'] and not row['bullet_contact'], 'unexpected Bullet rows')
                else:
                    require(row['bullet_joint'] + row['bullet_contact'] > 0, 'inactive mixed route')
            route_rows.append(row)
        labels = set()
        for line in log.read_text().splitlines():
            if line.startswith('compare '):
                _, case, pair, *items = line.split()
                require(case == name and pair not in labels, 'bad comparison record')
                labels.add(pair)
                metric = dict(scene=name, pair=pair)
                for item in items:
                    field, value = item.split('=')
                    require(math.isfinite(float(value)), 'invalid metric')
                    metric[field] = float(value)
                metrics.append(metric)
                if pair == 'full_sdk':
                    x = math.fsum(float(r['wall_n']) for r in rows['full'])
                    y = math.fsum(float(r['wall_n']) for r in rows['sdk'])
                    err = abs(x-y) / (1+y)
                    require(err <= metric['total'] + 1e-8, name + ' impulse mismatch')
                    if not metric['uniform_total']:
                        misses.append(dict(scene=name, project=x, sdk=y, error=err))
        require(labels == {'mixed_full','full_sdk','mixed_sdk'}, 'missing comparison ' + name)
    table(destination / 'routes.csv', route_rows)
    table(destination / 'comparisons.csv', metrics)
    summary = dict(scenes=len(cases), frames_per_route=sum(row['frames'] for row in route_rows
                    if row['route'] == 'sdk'), uniform_total_misses=misses, trace_sha256=manifest,
                    repeated=len(cases), standalone=len(cases), worst={})
    for pair in ('mixed_full','full_sdk','mixed_sdk'):
        summary['worst'][pair] = {}
        for field in ('pos','rot','speed','vrms','spin','normal','nrms','joint','total','hit','accel','residual'):
            peak = max((m for m in metrics if m['pair'] == pair), key=lambda m: m[field])
            summary['worst'][pair][field] = [peak['scene'], peak[field]]
    (destination / 'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, required=True, help='configured CMake build with CPU geometry and SDK oracle')
    parser.add_argument('--output', type=Path, required=True, help='new directory, never overwrites an earlier run')
    parser.add_argument('--uniform', action='store_true', help='also require the same cumulative threshold across precisions')
    args = parser.parse_args()
    binary_dir = args.build.resolve() / 'test' / 'PhysXArticulationState'
    cases = (binary_dir / 'three_path_cases.txt').read_text().splitlines()
    require(cases and len(set(cases)) == len(cases) and all(c.replace('_','').isalnum() for c in cases), 'case list')
    result = analyze(binary_dir,args.output.resolve(),cases)
    print(json.dumps({k:v for k,v in result.items() if k!='trace_sha256'}, indent=2))
    if args.uniform and result['uniform_total_misses']:
        raise SystemExit(3)


if __name__ == '__main__':
    main()
