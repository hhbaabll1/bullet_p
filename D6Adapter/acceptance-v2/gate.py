"""Offline review of immutable trial output. Exit 3 denotes complete evidence with failed gates."""
import collections,csv,hashlib,json,itertools,sys,xml.etree.ElementTree as ET,math,os
from pathlib import Path
if not __debug__:raise RuntimeError('Do not disable assertions')
S=Path(__file__).resolve().parent
R=Path(sys.argv[1]).resolve(strict=True)
def read(rel):return (R/rel).read_text('utf-8-sig')
def digest(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def load(path):return json.loads(read(path))
def table(path):
    with (R/path).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def write(name,columns,rows):
    with (R/name).open('w',encoding='utf-8-sig',newline='') as f:
        out=csv.writer(f);out.writerow(columns.split());out.writerows(rows)
def expect(v,reason):
    if not v:raise ValueError(reason)
def xml(rel,n):
    items=ET.parse(R/rel).getroot().findall('testcase')
    out={x.get('name'):int(x.get('status')=='run' and all(x.find(t) is None for t in ['error','failure','skipped'])) for x in items}
    expect(len(items)==len(out)==n,rel)
    return out
out={}
for n,v in [('tree',148),('sanitized',148),('history',108),('original',6),('profile',1),('sdk',145),('checked-sdk',145)]:
    results=xml(n+'/results.xml',v)
    out[n]=dict(passed=sum(results.values()),total=v,failed=sorted(k for k,x in results.items() if not x))
    if n=='tree':ref=results
    if n=='sanitized':expect(ref.keys()==results.keys(),'missing sanitizer cases')
    if n=='history':hist=results
assert (R/'tree/rows/external.tsv').read_bytes()==(R/'tree/rows/original.tsv').read_bytes()
assert 'differences=0' in read('tree/oracle.log') and 'differences=0' in read('tree/corpus.log')
assert not read('history/evidence/domain/differences.txt') and not read('profile/domain/differences.txt')
for k in ['history/evidence/domain','profile/domain']:
    assert len(read(k+'/external.csv').splitlines())==1606
standalone={t['name'].split('/')[1]:int(t['code']==0) for t in load('evidence/replay/commands.json') if t['name'].startswith('original/')}
with (S/'base/declarations.tsv').open(encoding='utf-8-sig') as f:
    source=list(csv.DictReader(f,delimiter='\t'))
assert len({t['name'] for t in source})==len(source)==191
assert set(standalone)=={t['name'] for t in source if t['group'] in ['basic','rendered']}
profiles={}
for n in ['sdk','checked-sdk']:
    a=load(n+'/summary.json')
    assert a['sdk_registry_match'] and a['a14_passed']
    cases=table(n+'/cases.csv')
    tests={r['case']:int(r['passed']) for r in cases}
    assert tests==xml(n+'/results.xml',145)
    assert all(int(r['checks'])>0 for r in cases)
    assert len(set(tests)&set(hist))==81
    if n=='sdk':assert all(hist[k]==tests[k] for k in set(tests)&set(hist))
    assert set(tests)=={t['name'] for t in source if t['group']=='sdk'}
    shared=xml(n+'/shared.xml',34)
    assert set(shared)=={t['name'] for t in source if t['planned_runs']=='2'}
    assert int(read(n+'/ctest.exit'))==(0 if all(tests.values()) else 8)
    profiles[n]=tests,shared
    out[n]['shared34']=sum(shared.values())
    assert a['strict_native']['matched_preparation_stops']==a['strict_stored']['matched_preparation_stops']==128
    for mode in ('native','stored'):
        z=a['strict_'+mode]
        assert z['trajectory_state_differences']==z['continuous'] and z['trajectory_reconstruction']<=z['reconstruction']
    assert a['prepared']['field_failures']==len(table(n+'/prepared-failures.csv'))
    out[n]['strict']=[a['strict_'+mode][f] for mode in ('native','stored') for f in ('continuous','reconstruction')]+[a['strict_near'][k] for k in ('motion','velocity','pose')]+[a['prepared']['field_failures']]
    out[n]['strict_passed']=a['strict_passed']
combined=[]
for a in source:
    k=a['name']
    windows=sum(x in ('sdk-pgs','response','shader') for x in a['selected'].split(','))
    combined.append([k,a['group'],a['command_template'],a['selected'],standalone.get(k,''),*[q.get(k,'') for m in profiles.values() for q in m], '未在 Windows Checked 实跑' if windows else '', '缺 Stage2' if k not in standalone and k not in profiles['sdk'][0] else ''])
assert sum(bool(r[-1]) for r in combined)==4 and sum(bool(r[-2]) for r in combined)==103
write('registry191.csv','name group invocation selection standalone release shared_release checked shared_checked Windows notes',combined)
out['standalone']=sum(standalone.values())
out['host']={}
for p in ['float','double']:
    a=load('evidence/confirmed/summary.json')[p]
    assert a['all']==1996 and a['D6_scope']==356
    x=xml('evidence/confirmed/'+p+'/report.xml',1996)
    assert sum(x.values())==a['passed']
    c=table('paths/'+p+'/complex/comparisons.csv')
    b=load('paths/'+p+'/base/summary.json')
    bad=[(v['scene'],v['pair']) for v in c if v['passed']!='True']
    assert len(c)==36 and len({v['scene'] for v in c})==12 and b['scenes']==33
    assert int(read('paths/'+p+'/complex.rc'))==(3 if bad else 0)
    assert int(read('paths/'+p+'/base.rc'))==0 and not b['uniform_total_misses']
    assert 'PASS V1 tests=55' in read('tree/v1-'+p+'.log')
    out['host'][p]=dict(baseline=a,complex=bad)
a=load('numeric/summary.json')
assert a['samples']==15360 and a['slices']==420 and not any(a['raw_differences'].values())
d=table('numeric/phase-deltas.csv')
sync=table('numeric/sync/comparison.csv')
assert len(d)==5376 and len(sync)==1152
for x in d:
    assert math.isfinite(float(x['absolute_error']))
    assert int(x['inside'])==int(abs(float(x['source'])-float(x['v2']))<=float(x['tolerance']))
out['phase_outside']=dict(collections.Counter(x['precision']+'/'+x['case']+'/'+x['field'] for x in d if x['inside']=='0'))
out['synchronized_outside']=sum(x['sync_pass']=='0' for x in sync)
out['trajectory_unexpected']=a['unexpected']
assert int(read('before.rc'))==int(read('after.rc'))==0
assert len(table('boundary/summary.csv'))==72
for p in ('float','double'):
    records=table('boundary/'+p+'.csv')
    assert len(records)==48 and all(int(x['status'])==0 and abs(float(x['d6_x']))>1e-4 and float(x['normal'])>1e-4 and (x['route']=='2' or float(x['si_reaction'])>1e-4) for x in records)
out['isolation']=len(table('sse-probe/results.csv'))
assert out['isolation']==10
rows=table('x06.csv')
assert len(rows)==72 and sum(int(x['states']) for x in rows)==4608 and all(x['pass']=='1' for x in rows)
out['scope']=load('features/summary.json')
assert not out['scope']['missing']
scope=table('features/acceptance.csv')
assert len(scope)==540
selected=[r for r in scope if r['顺序19']=='是']
assert len(selected)==300
out['step19']=dict(collections.Counter(r['本轮状态'] for r in selected))
with (R/'step19.csv').open('w',encoding='utf-8-sig',newline='') as f:
    o=csv.DictWriter(f,fieldnames=selected[0].keys());o.writeheader();o.writerows(selected)
out['passed']=all(not v['failed'] for v in [out[k] for k in ('tree','sanitized','history','original','profile','sdk','checked-sdk')]) and not a['unexpected'] and all(out[k]['strict_passed'] for k in profiles) and out['scope']['status']=='scoped' and all(not x['complex'] and not x['baseline']['failures'] for x in out['host'].values())
(R/'gate.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n')
print('Evidence checked. Strict suite passed =',out['passed'],out['step19'])
sys.exit(0 if out['passed'] else 3)
