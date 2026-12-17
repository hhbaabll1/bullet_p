"""Recompute impulse errors directly from Step 17 CSVs using double precision."""
import csv, json, math
from pathlib import Path

root = Path(__file__).resolve().parent
rows = []
for precision in ('float', 'double'):
    d = root / precision / 'traces'
    j = json.loads((d / 'summary.json').read_text())
    with (d / 'comparisons.csv').open(newline='') as stream:
        reported = list(csv.DictReader(stream))
    assert len(reported) == 3 * j['scenes']
    for scene in j['trace_sha256']:
        with (d / (scene + '.csv')).open(newline='') as stream:
            data = list(csv.DictReader(stream))
        by_route = {r: [row for row in data if row['route'] == r] for r in ('mixed','full','sdk')}
        for left,right in [('mixed','full'), ('mixed','sdk'), ('full','sdk')]:
            pair = left + '_' + right
            a,b = by_route[left],by_route[right]
            assert len(a) == len(b)
            m, = [k for k in reported if k['scene'] == scene and k['pair'] == pair]
            def total(data, key):
                return math.fsum(float(row[key]) for row in data)
            def err(key):
                return abs(total(a,key) - total(b,key)) / (1 + total(b,key))
            def first(data):
                return next(i for i, v in enumerate(data) if float(v['wall_n']) > 1e-6)
            fraction = max(err('wall_n'), err('link_n'))
            hit = abs(first(a)-first(b))
            assert hit == float(m['hit'])
            assert math.isclose(fraction,float(m['total']),rel_tol=6e-6,abs_tol=1e-12)
            assert (fraction < .001) == bool(float(m['uniform_total']))
            rows.append(dict(precision=precision, scene=scene, pair=pair, wall=err('wall_n'),
                             link=err('link_n'), first_difference=hit, total=fraction,
                             threshold=.001 if left=='full' else .05, accepted=int(fraction < (.001 if left=='full' else .05))))
        if scene == 'friction':
            a,b = by_route['full'],by_route['sdk']
            with (d.parent / 'friction-split.csv').open('w', newline='') as output:
                writer = csv.writer(output)
                writer.writerow(['frame','stationary_loaded','v_full','v_sdk','wall_full','wall_sdk','difference','cumulative'])
                totals = {False:[],True:[]}
                sums = []
                for x,y in zip(a,b):
                    xf,yf = float(x['wall_n']),float(y['wall_n'])
                    vx,vy = float(x['qd0']),float(y['qd0'])
                    test = min(xf,yf)>0 and max(abs(vx),abs(vy)) < 1e-6
                    sums.append(xf-yf)
                    totals[test].append(xf-yf)
                    writer.writerow([x['frame'],int(test),vx,vy,xf,yf,xf-yf,math.fsum(sums)])
                for key,values in totals.items():
                    print(precision, 'stationary_loaded', int(key),len(values),math.fsum(values),math.fsum(map(abs,values)))
with (root/'impulse-audit.csv').open('w', newline='') as out:
    writer = csv.DictWriter(out, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
miss = [x for x in rows if not x['accepted']]
print('Checked',len(rows),'comparisons, misses',miss)
assert len(rows)==198 and [(x['precision'],x['scene'],x['pair']) for x in miss]==[('double','friction','full_sdk')]

