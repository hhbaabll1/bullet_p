"""Locked 22.3 gate. Timing columns and RSS are not physical acceptance criteria."""
import csv,json,sys,os,hashlib,subprocess as sp,math
from pathlib import Path
assert __debug__
W,R,R22=[Path(os.environ[k]) for k in 'W R R22'.split()]
kind=sys.argv[1]
assert kind in ('release','san')
q=W/kind/'budget'
out=R/('budget-'+kind)
plugin=W/kind/'install/lib/libD6Build.so.2'
old=R22/'budget/baseline.csv'
ref=list(csv.DictReader(old.open()))
assert len(ref)==24 and len(set((a['precision'],a['route'],a['mode']) for a in ref))==24
names=['','1','2','3A','3B']
modes=['builtin','advanced','paired','restart']
fields='checksum peak_x gap peak_v point_impulse fixed_impulse d6_impulse si_published tgs_rows overlap'.split()
extra='joint_steps blocks si_preconditioned tgs_coupled position_visits velocity_visits restored triplets force_max_abs_N'.split()
log=(out/'tests.jsonl').open('w')
def test(a,enabled,variant=0):
    p,route,mode=[a[k] for k in ('precision','route','mode')]
    prog='variants' if variant else 'fixture'
    cmd=[str(q/(prog+'-'+p)),str(plugin),str(names.index(route)),str(modes.index(mode)),'2']
    env=dict(os.environ,ASAN_OPTIONS='detect_leaks=1:halt_on_error=1',UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1',D6_VARIANT=str(variant))
    env.pop('D6_ENABLE_BLOCK',None)
    if enabled:env['D6_ENABLE_BLOCK']='1'
    v=sp.run(cmd,capture_output=True,text=True,env=env)
    print(json.dumps(dict(command=cmd,variant=variant,enabled=enabled,stdout=v.stdout,stderr=v.stderr,rc=v.returncode)),file=log,flush=True)
    assert v.returncode==0,(cmd,v.stderr[:900])
    rows=list(csv.reader(v.stdout.splitlines()))
    assert len(rows)==2 and all(len(x)==44 for x in rows) and rows[0][1:11]==rows[1][1:11]
    values=dict(zip(fields,rows[0][1:11]))
    assert all(math.isfinite(float(values[f])) for f in fields[1:])
    counts=['0']*9
    if enabled:
        trace=v.stderr.splitlines()
        assert len(trace)==2 and trace[0]==trace[1] and trace[0].startswith('counts '),trace
        counts=trace[0].split()[1:]
        assert len(counts)==9
    else:assert not v.stderr
    result=dict(precision=p,route=route,mode=mode,case=variant,enabled=int(enabled),**values,**dict(zip(extra,counts)))
    result['strict']=int(float(values['peak_x'])<=1e-4 and float(values['gap'])<=1e-4 and float(values['peak_v'])<=5e-3)
    return result
def same(a,b):
    for f in fields:
        assert (a[f]==b[f] if f=='checksum' else float(a[f])==float(b[f])),(a,b,f)
def save(name,x):
    with (out/name).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(x[0]))
        w.writeheader();w.writerows(x)
def check(z,apply):
    assert (z['si_published'],z['tgs_rows'],z['overlap'])==('32','48','6')
    blocks=(640 if z['mode']=='restart' else 320) if apply else 0
    assert [int(z[f]) for f in extra[:8]]==[40,blocks,2*blocks,blocks,160,80,2*blocks,320],z
    if apply:
        assert z['strict'] and float(z['force_max_abs_N'])<=1.e-5,z
        if not z['case']:
            for force,f in zip([2,5,6],fields[4:7]):assert abs(float(z[f])*128-force)<=1.e-5
base=[];live=[];more=[]
for a in ref:
    assert [int(a[k]) for k in ('positions','velocities','subdivisions','frames')]==[4,2,1,40]
    assert float(a['dt_s'])==1/128
    off=test(a,False)
    same(a,off)
    assert int(a['strict'])==off['strict']
    base.append(off)
    on=test(a,True)
    if a['route']=='3A':check(on,True)
    else:
        same(a,on)
        assert int(on['blocks'])==0
    live.append(on)
save('off.csv',base);save('on.csv',live)
assert sum(x['strict'] for x in base)==16 and sum(x['strict'] for x in live)==24
for a in ref:
    if a['route']!='3A':continue
    for variant in range(1,7):
        z=test(a,True,variant)
        check(z,variant<=3)
        if variant>3:
            control=test(a,False,variant)
            same(z,control)
            more.append(control)
        more.append(z)
save('stress.csv',more)
def summary(data):
    v=[x for x in data if x['route']=='3A']
    return dict(n=len(v),passed=sum(x['strict'] for x in v),**{k:max(float(x[k]) for x in v) for k in ['peak_x','gap','peak_v','force_max_abs_N']})
report=dict(repeats=2,frames=40,dt=1/128,positions=4,velocities=2,steps=1,ref_sha256=hashlib.sha256(old.read_bytes()).hexdigest(),
            off_identical=24,unrelated_identical=16,strict_all=24,strict_external_3A=6,strict_builtin_3A=2,off=summary(base),on=summary(live),
            stress=summary([x for x in more if x['case']<=3]),fallback_matched=24,rows_checked_per_frame=[32,48],overlap=6)
report['off'].pop('force_max_abs_N')
for p in ('float','double'):report[p]=summary([x for x in live if x['precision']==p])
(out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
print(kind,report['on'],report['stress'],'PASS')
