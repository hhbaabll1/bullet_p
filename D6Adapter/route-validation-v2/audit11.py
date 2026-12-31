#!/usr/bin/env python3
"""Archive verified results, including the numerical limitations. Exit 3 means strict gate open."""
import csv, hashlib, json, shutil, sys, subprocess as sp, zipfile
from xml.etree import ElementTree as ET
from collections import Counter
from pathlib import Path
if not __debug__:raise RuntimeError('assertions required')
s=Path(__file__).resolve().parent
r=Path(sys.argv[1]).resolve(strict=True)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def verify(d,f):sp.run(['sha256sum','--quiet','-c',str(f)],cwd=d,check=True)
def text(n):return (r/n).read_text()
def read(n):return json.loads(text(n))
def rows(n):
    with (r/n).open(newline='') as f:return list(csv.DictReader(f))
verify(s,'SOURCE.sha256')
sp.run(['bash','-n',s/'replay.sh'],check=True)
jobs='before normal checked sdk numeric legacy workers phases fixtures boundary four four_checked four_tree four_public2 controls analysis after'.split()
for k in jobs:assert int(text(k+'.rc'))==0,k
assert text('before.git')==text('after.git')==(r.parent/'d6-fp64-step10-20261220-01/after.git').read_text()
assert 'BOTH GIT + BUILD CONFIG UNCHANGED' in text('after.log')
verify(r,'baseline.sha256')
verify(r,'fixtures/inputs.sha256')
for path,files in [('src-fixtures',['fixtures11.py']),('src-four',['CMakeLists.txt','four.sh','four.cpp']),
                   ('src-extra',['four.cpp','CMakeLists.txt','four.sh','asan11.py']),
                   ('src-diag',['analyze11.py','controls11.py','four.cpp'])]:
    if (r/path).exists():
        for f in files:assert sha(r/path/f)==sha(s/f),f
xml={}
for case,count in [('final/results',184),('checked/results',184),('sdk/tree',99),('sdk/public2',99)]:
    root=ET.parse(r/(case+'.xml')).getroot()
    assert int(root.attrib['tests'])==len(root.findall('testcase'))==count
    assert not sum(int(root.attrib.get(k,0)) for k in ('failures','errors','skipped','disabled'))
    xml[case]=count
for p in ('float','double'):assert 'PASS V1 tests=55' in text('final/v1-'+p+'.log')
assert 'physical_steps=81920' in text('final/results.xml')
m=read('matrix/summary.json')
assert m['matched']==196 and m['frames']==7840 and not m['failures']
fx=read('fixtures/results.json')
assert len(fx)==30 and all(x['rc']==0 and 'PASS' in x['output'] for x in fx.values())
for x in read('worker9check/summary.json').values():assert x['fields']==8396 and x['outside']==0
assert 'observed_seeds=72/48/72/48 exact=240 exact_dv=144 budget_rejections=192' in text('workers.log')
assert int(text('original_numeric.status'))==1
profiles={}
for p in ('numeric','native','source32','mixed64','host64'):
    j=read(p+'/summary.json')
    assert (j['poses'],j['raw_rows'],j['fields'])==(238,459,12512)
    assert all(int(x['different'])==0 for x in rows(p+'/rows.csv'))
    delta=rows(p+'/phase-deltas.csv')
    bad=[x for x in delta if x['inside']=='0']
    assert len(delta)==5376 and all(x['precision']=='double' and x['case'] in ('lock_x_pair','limit_pair')
        and x['field'] in ('position_rhs','velocity_rhs') for x in bad)
    assert len(bad)==dict(numeric=53,native=50,source32=0,mixed64=53,host64=50)[p]
    assert j['unexpected']==(['double/phase'] if bad else [])
    comp=rows(p+'/comparisons.csv')
    assert not [v for v in comp if v['role']=='acceptance' and v['inside']!='1']
    profiles[p]=dict(outside=len(bad),fields=dict(Counter(x['field'] for x in bad)),cases=dict(Counter(x['case'] for x in bad)))
table=rows('analysis/translation.csv')
passed=sum(int(x['passed']) for x in table)
assert sum(int(x['cases']) for x in table)==552 and passed==240
assert all(int(x['passed'])==int(x['cases']) for x in table if x['relative']=='1' and x['tgs_float']=='0')
counts=rows('analysis/routes.csv')
assert [x['route'] for x in counts]==['1','2','3A','3B']
assert [int(x['hot']) for x in counts]==[1510,898,2940,938]
for x in counts:
    assert float(x['seed_error'])==0 and float(x['double_momentum_error'])<2e-10
for row in rows('analysis/replicas.csv'):
    for f in ('frames','events'):
        assert sha(r/row['build']/(f+'.csv'))==row[f]
assert len(rows('analysis/remove_peer.csv'))==84
orders=rows('controls/orders.csv')
assert len(orders)==576 and all(v['first']!=v['reverse_first'] for v in orders)
reg=[]
for p in ('4','16'):
    for n in ('1','3'):
        batch=[v for v in orders if v['position']==p and v['route']==n]
        reg.append(dict(position=int(p),velocity=int(p)//2,route='1' if n=='1' else '3A',
          **{k:max(float(o[k]) for o in batch) for k in ('dx','dv','di','dfdt')}))
obs=rows('controls/boundary.csv')
assert len(obs)==72 and sum(float(x['max_motion_delta'])==0 for x in obs)==64
assert Counter(x['observation'] for x in rows('boundary/summary.csv'))=={'identical':64,'changed':8}
gate=dict(execution='PASS',routing='PASS',strict_numerical='OPEN',git_push=False,host_source_unchanged=True,
          tests=xml,v1_per_precision=55,fixtures=len(fx),frozen_traces=m,observed_frames=11184,
          batch_events=215712,paired_worlds=917,reroutes_and_topology_changes=120,grid_guards=605,
          routes=counts,phase_comparison=profiles,translation_passed=passed,translation_total=552,
          translation=table,order_controls=reg,boundary_unchanged_per_suite=64,boundary_positive_controls_per_suite=8,
          limits=['TGS absolute-coordinate construction','optional native float state','original PGS RHS',
                  'finite-iteration ordering','F06/F07/F08 response not demonstrated'])
print(json.dumps({k:gate[k] for k in ('execution','routing','strict_numerical','translation_passed','phase_comparison')}))
if '--check' in sys.argv:sys.exit(0)
assert not any((r/k).exists() for k in ('REPORT.md','HANDOFF.md','route-validation-v2','gate.json','bundle.sha256','audit.zip'))
shutil.copytree(s,r/'route-validation-v2')
for k in ('REPORT.md','HANDOFF.md'):shutil.copy2(s/k,r/k)
(r/'gate.json').write_text(json.dumps(gate,indent=2)+'\n')
files=set()
def add(p):
    assert p.is_file() and not p.is_symlink(),p
    files.add(p.relative_to(r).as_posix())
for k in ('REPORT.md','HANDOFF.md','gate.json','before.git','after.git','baseline.sha256','original_numeric.status'):add(r/k)
for k in jobs:
    for ext in ('.log','.rc'):add(r/(k+ext))
for k in ('route-validation-v2','analysis','fixtures','four','controls','boundary','worker9check','matrix','sdk',
          'numeric','native','source32','mixed64','host64'):
    for p in (r/k).rglob('*'):
        if p.is_file():add(p)
for k in ('final','checked'):
    for f in ('results.xml','ctest.log','build.log','commands.log','configure.log'):add(r/k/f)
    for p in (r/k).glob('v1-*.log'):add(p)
for k in ('four_tree','four_public2','four_checked'):
    for p in (r/k).glob('*.log'):add(p)
for v in text('baseline.sha256').splitlines():add(r/v.split('  ',1)[1])
manifest=''.join(sha(r/k)+'  '+k+'\n' for k in sorted(files))
(r/'bundle.sha256').write_text(manifest)
verify(r,'bundle.sha256')
with zipfile.ZipFile(r/'audit.zip','x',compression=zipfile.ZIP_DEFLATED,compresslevel=5,strict_timestamps=False) as z:
    for k in sorted(files):z.write(r/k,k)
    z.writestr('SHA256SUMS',manifest)
print('archive',len(files),sha(r/'audit.zip'))
sys.exit(3)
