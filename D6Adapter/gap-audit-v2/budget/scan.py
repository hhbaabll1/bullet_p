"""Fixed-budget trace replay; compare separate convergence budgets without altering the baseline."""
import os,json,csv,subprocess as sp,hashlib,math,shlex
from pathlib import Path
assert __debug__
a,j,old,w,r,z,i=[Path(os.environ[k]).resolve() for k in 'A J OLD W R Z I'.split()]
w=w/'budget';r=r/'budget';z=z/'budget'
routes=['','1','2','3A','3B']
policies=['builtin','advanced','paired','restart']
precisions=['float','double']
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
src=a/'host-cost-pgs-v2/fixture.cpp'
prev=old/'official/points.csv'
assert sha(src)=='927e754c3ca11088961b7b2c9240660d29e58aae62783ce50f573c8175d390e1'
assert sha(src)==sha(a/'performance-v2/routes/fixture.cpp')
plugin=i/'lib/libD6Build.so.2'
t=src.read_text()
def replace(a,b):
    global t
    assert t.count(a)==1,a
    t=t.replace(a,b)
replace('constexpr int N=8,Frames=40,Warm=8;\nconstexpr double dt=1./128;',
        'constexpr int N=8,Warm=8;\nunsigned positions,velocities;int subdivisions,Frames;double dt;')
replace('std::array<long long,Frames> ns{};', 'std::array<long long,40*8> ns{};')
replace('const int sign=(frame/8)%2?', 'const int sign=(frame/(8*subdivisions))%2?')
replace('si.m_numIterations=6;', 'si.m_numIterations=int(positions+velocities);')
replace('w.setTgsIterations(4,2);', 'w.setTgsIterations(positions,velocities);REQUIRE(w.getTgsStatus().isOk());')
replace('sizeof opt,4,2,','sizeof opt,positions,velocities,')
replace('(coupled?6:0)','(coupled?int(positions+velocities):0)')
replace('tr.position_iterations==4 && tr.velocity_iterations==2','tr.position_iterations==positions && tr.velocity_iterations==velocities')
replace('REQUIRE(argc==5);','''REQUIRE(argc==8);
    positions=std::stoul(argv[5]);velocities=std::stoul(argv[6]);subdivisions=std::stoi(argv[7]);
    REQUIRE(positions>0 && velocities>0 && subdivisions>=1 && subdivisions<=8);
    Frames=40*subdivisions;dt=1./(128*subdivisions);''')
cpp=w/'route_budget.cpp'
cpp.write_text(t)
(r/'fixture.diff').write_text(''.join(__import__('difflib').unified_diff(src.read_text().splitlines(True),t.splitlines(True),'fixture.cpp','route_budget.cpp')))
refs={(x['precision'],x['route'],x['mode']):x for x in csv.DictReader(prev.open()) if x['arm']=='next'}
assert len(refs)==24
inputs={p:sha(p) for p in [src,prev,plugin,cpp,Path(__file__)]}
cmdlog=(r/'commands.jsonl').open('w')
def run(args):
    args=list(map(str,args))
    ret=sp.run(args,stdout=sp.PIPE,stderr=sp.PIPE,text=True)
    print(json.dumps(dict(cmd=args,rc=ret.returncode,stderr=ret.stderr)),file=cmdlog,flush=True)
    if ret.returncode:raise RuntimeError((shlex.join(args),ret.returncode,ret.stderr[:2000]))
    return ret.stdout
for p in precisions:
    opt=['-DBT_USE_DOUBLE_PRECISION','-DD6_HOST_BYTES=8'] if p=='double' else ['-DD6_HOST_BYTES=4']
    libs=[i/f'lib/libD6BuildHost_{p}.a',i/f'host/lib/{p}/libBulletDynamics.a',i/f'host/lib/{p}/libBulletCollision.a',j/f'deps/build/native-complex-20261215/{p}/src/LinearMath/libLinearMath.a']
    inputs.update({f:sha(f) for f in libs})
    run(['c++','-std=c++17','-O3','-DNDEBUG','-ffp-contract=off',*opt,'-pthread','-DCLIENT','-isystem',i/'include','-isystem',i/'host/include','-isystem',j/'deps/src',cpp,*libs,'-ldl','-o',w/('budget-'+p)])
    inputs[w/('budget-'+p)]=sha(w/('budget-'+p))
(r/'inputs.sha256').write_text(''.join(v+'  '+str(k)+'\n' for k,v in inputs.items()))
fields='checksum peak_x gap peak_v point_impulse fixed_impulse d6_impulse si_published tgs_rows overlap'.split()
def probe(p,route,mode,pos,vel,sub):
    out=run([w/('budget-'+p),plugin,route,mode,2,pos,vel,sub])
    v=list(csv.reader(out.splitlines()))
    assert len(v)==2 and all(len(x)==40*sub-8+12 for x in v) and v[0][1:11]==v[1][1:11],v
    data=dict(zip(fields,v[0][1:11]))
    x,g,y=map(float,[data[n] for n in fields[1:4]])
    assert all(math.isfinite(float(data[n])) for n in fields[1:]) and int(data['overlap'])==((pos+vel) if route>2 else 0)
    strict=int(x<=1.e-4 and g<=1.e-4 and y<=5.e-3)
    loose=int(x<=1.e-3 and g<=1.e-3 and y<=5.e-2)
    baseline=(pos,vel,sub)==(4,2,1)
    if baseline:
        q=refs[p,routes[route],policies[mode]]
        assert data['checksum']==q['checksum'] and all(float(data[n])==float(q[n]) for n in fields[1:]),(q,data)
        assert strict==int(q['strict']) and loose==int(q['loose'])
    return dict(precision=p,route=routes[route],mode=policies[mode],positions=pos,velocities=vel,subdivisions=sub,frames=sub*40,
                dt_s=1/(128*sub),sweeps_per_original_frame=sub*(pos+vel),**data,peak_d6_force_N=float(data['d6_impulse'])*128*sub,
                strict=strict,loose=loose,baseline_match='yes' if baseline else 'separate',repeat_match='yes')
def save(name,items):
    with (r/name).open('w',newline='') as f:
        q=csv.DictWriter(f,fieldnames=list(items[0]));q.writeheader();q.writerows(items)
base=[probe(p,route,m,4,2,1) for p in precisions for route in range(1,5) for m in range(4 if route in (1,3) else 2)]
save('baseline.csv',base)
assert len(base)==24 and all(x['loose'] for x in base)
assert sum(x['strict'] for x in base)==16 and all(not x['strict'] for x in base if x['route']=='3A')
print('3A fixed replay 24/24 identical to prior. Strict 16/24, 3A 0/8.',flush=True)
grid=[(4,2,1),(4,4,1),(6,2,1),(8,2,1),(8,4,1),(12,4,1),(16,4,1),(16,8,1),(24,8,1),(32,8,1),(48,8,1),(64,8,1),(96,16,1),(128,16,1)]
grid+=[(pos,vel,s) for s in [2,4,8] for pos,vel in [(4,2),(8,4),(16,8),(32,8)]]
scan=[x for x in base if x['route']=='3A']
for pos,vel,sub in grid[1:]:
    scan.extend(probe(p,3,m,pos,vel,sub) for p in precisions for m in range(4))
save('scan.csv',scan)
def score(x):return (x['sweeps_per_original_frame'],x['subdivisions'],x['positions'],x['velocities'])
def key(x):return x['precision'],x['mode']
best=[];summary=dict(baseline_count=len(base),baseline_strict=sum(x['strict'] for x in base),baseline_3a_strict=0,
    points=len(scan),repeats=2,policy='fixed 4+2 remains outside strict; separate sweep counts and step splits are convergence tests only')
for cat in ['same_dt','subdivided']:
    eligible=sorted([x for x in scan if (x['subdivisions']==1)==(cat=='same_dt') and x['strict']],key=score)
    bests={}
    for x in eligible:bests.setdefault(key(x),x)
    best.extend(dict(category=cat,**x) for x in bests.values())
    summary['strict_'+cat]=len(bests)
    common=next((x for x in eligible if sum(score(y)==score(x) for y in eligible)==8),None)
    summary['common_'+cat]=({k:common[k] for k in ['positions','velocities','subdivisions','sweeps_per_original_frame']} if common else None)
assert all(sha(p)==v for p,v in inputs.items())
if best:save('best.csv',best)
else:(r/'best.csv').write_text('category,'+','.join(scan[0])+'\n')
(r/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print('3A convergence',json.dumps(summary),flush=True)
