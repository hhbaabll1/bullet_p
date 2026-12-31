"""Reuse the pinned Step 10 assertions without rerunning its publication workflow."""
import hashlib,sys
from pathlib import Path
if not __debug__:raise RuntimeError('enable assertions')
w,r=map(Path,sys.argv[1:]);s=w.parents[1]/'spatial-precision-v2'
src=s/'audit10.py'
assert hashlib.sha256(src.read_bytes()).hexdigest()=='607510dc3a3285ccb883f39801d56c9213998712974352e83db7a93990eca47b'
data=src.read_text().splitlines(True)
# Use the original integrity, FP6/7/8/9/10, seed, raw, oracle, compatibility and spatial checks.
# Skip only the old job names, staging locations, Step 10 summary generation and export.
def section(i,j):return ''.join(data[i-1:j])
rules=section(1,18)+section(22,23)+section(34,190)
for before,after in [('loads.log','crosswidth.log'),('evolution.log','motion.log'),('xyz.log','axes.log'),('workercheck.log','workers.log'),('sanity.log','safe.log')]:
    assert rules.count(before)==1,before
    rules=rules.replace(before,after)
ns={'__file__':str(src),'__name__':'__main__'}
exec(compile(rules,str(src),mode='exec'),ns)
import json,csv
results={h:ns[h] for h in ('phases','grid','summary','oracle','tols')}
for mode,z in results['grid'].items():print(mode,z['passed'],z['passed_pressure'],results['summary'][mode]['original']['within_original'])
def load(n):
    with (r/n).open() as f:return list(csv.DictReader(f))
order=load('controls/orders.csv')
results['order']={}
for route in ['1','3A']:
    for budget in [4,16]:
        lines=[q for q in order if q['route']=={'1':'1','3A':'3'}[route] and int(q['position'])==budget]
        assert len(lines)==144
        results['order'][route+'-'+str(budget)]={k:max(float(q[k]) for q in lines) for k in ('dx','dv','di','dfdt')}
for k in ['numeric','mixed64','host64','source32','native']:
    q=load(k+'/phase-deltas.csv')
    diff=[x for x in q if int(x['inside'])==0]
    assert len(diff)==dict(numeric=53,mixed64=53,host64=50,source32=0,native=50)[k]
    if diff:assert {t['case'] for t in diff}=={'lock_x_pair','limit_pair'}
    assert all(x['field'] in ('velocity_rhs','position_rhs') and x['precision']=='double' for x in diff)
    results.setdefault('phase_stats',{})[k]={f:sum(x['field']==f for x in diff) for f in ('position_rhs','velocity_rhs')}
with (r/'measurement.json').open('x') as f:json.dump(results,f,indent=2)
print('PASS original thresholds preserved. Strict equality separately judged.')
