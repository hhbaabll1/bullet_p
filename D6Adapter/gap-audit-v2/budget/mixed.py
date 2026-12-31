"""Route companions on the frozen 96 input cells. This is not the unmodified upstream PGS benchmark."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from collections import Counter
import itertools,csv,subprocess as sp,os,json,hashlib,sys
assert __debug__
a,j,w,r,z,i=[Path(os.environ[k]).resolve() for k in 'A J W R Z I'.split()]
w=w/'budget';r=r/'budget';z=z/'budget'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
src=a/'performance-v2/fixed/matrix.cpp'
oracle=src.with_name('oracle.csv')
assert sha(src)=='fbe242af3d340db3aa5da5b7c2ef80caa860051f1948f124db2642b779230bfc'
assert sha(oracle)=='f23ad0e3e29110151b1e96cecfdf212f79222a8dab9f708bfc6a8ab8de7943eb'
cases=list(csv.DictReader(oracle.open()))
top=['islands','chain'];n=['8','32','128'];prep=['legacy','improved-slerp'];modes=['plain','observe','warm','restart']
fields='topology joints preprocessing scaled mode'.split()
assert len(cases)==96 and {tuple(c[k] for k in fields) for c in cases}==set(itertools.product(top,n,prep,['0','1'],modes))
routes=['','1','2','3A','3B']
plugin=i/'lib/libD6Build.so.2'
t=src.read_text().split('void benchmark(Case z,')[0]
def edit(x,y):
    global t
    assert t.count(x)==1,x
    t=t.replace(x,y)
edit('#include <d6t/host.h>','#include <d6i/host.h>\n#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>')
edit('axis.drive={5,1.5f,1,0,0}', 'axis.drive={5,1.5f,1,0,1}')
edit('p.slerp={2,.75f,1,0,0}', 'p.slerp={2,.75f,1,0,1}')
edit('namespace fixed {','namespace fixed {\nint route;')
edit('    Run(Runtime& api,Case v):a(api),z(v) {','#include "mixed_extra.inc"\n    Run(Runtime& api,Case v):a(api),z(v) {')
edit('h.backend=D6X_PGS;','h.backend=isTgs?D6X_TGS:D6X_PGS;')
edit('}else SUCCESS(a.phases.step(w,&opt,sizeof opt,&tick,sizeof tick));',
     '}else if(isTgs){ SUCCESS(a.h.step(w,&tick,sizeof tick)); } else SUCCESS(a.phases.step(w,&opt,sizeof opt,&tick,sizeof tick));')
t+="""
}
int main(int argc,char** argv) try{
    using namespace fixed;
    REQUIRE_FP(argc==8);
    route=std::atoi(argv[2]);
    Case z{std::atoi(argv[3]),std::atoi(argv[4]),std::atoi(argv[5]),std::atoi(argv[6]),std::atoi(argv[7])};
    REQUIRE_FP(route>=1 && route<=4 && z.n>=8 && z.n<=128);
    Runtime h;h.init(argv[1],nullptr,false);
    {Run test(h,z);test.runGrid();test.close();}
    h.finish();
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"mixed: %s\\n",e.what());return 1;}
"""
cpp=w/'mixed.cpp';cpp.write_text(t)
inputs={f:sha(f) for f in [src,oracle,plugin,cpp,z/'mixed_extra.inc',Path(__file__)]}
precisions=['float','double']
with (r/'mixed-build.jsonl').open('w') as log:
    for p in precisions:
        opt=['-DBT_USE_DOUBLE_PRECISION','-DD6_HOST_BYTES=8'] if p=='double' else ['-DD6_HOST_BYTES=4']
        libs=[i/f'lib/libD6BuildHost_{p}.a',i/f'host/lib/{p}/libBulletDynamics.a',i/f'host/lib/{p}/libBulletCollision.a',j/f'deps/build/native-complex-20261215/{p}/src/LinearMath/libLinearMath.a']
        inputs.update({f:sha(f) for f in libs})
        cmd=['c++','-std=c++17','-O3','-DNDEBUG','-ffp-contract=off',*opt,'-pthread','-I',z,'-isystem',i/'include','-isystem',i/'host/include','-isystem',j/'deps/src','-idirafter',Path(os.environ['L'])/'scalar/install/include',cpp,*libs,'-ldl','-o',w/('mixed-'+p)]
        print(json.dumps(list(map(str,cmd))),file=log,flush=True)
        sp.run(cmd,check=True)
        inputs[w/('mixed-'+p)]=sha(w/('mixed-'+p))
(r/'mixed-inputs.sha256').write_text(''.join(v+'  '+str(k)+'\n' for k,v in inputs.items()))
metric='frames rejection si_published tgs_rows overlap d6_loaded p2p_loaded fixed_loaded captures ready position_seed_rows velocity_seed_rows nonzero_seed_mask_popcounts state_hash'.split()
def probe(task):
    p,k,idx=task;c=cases[idx]
    args=list(map(str,[w/('mixed-'+p),plugin,k,c['joints'],top.index(c['topology']),prep.index(c['preprocessing']),c['scaled'],modes.index(c['mode'])]))
    outs=[]
    for attempt in range(2):
        q=sp.run(args,text=True,capture_output=True)
        outs.append(dict(rc=q.returncode,stdout=q.stdout.strip(),stderr=q.stderr.strip()))
        if q.returncode:break
    row=dict(precision=p,route=routes[k],case=idx,**{k:c[k] for k in fields})
    row.update({n:'' for n in metric})
    err='';status='failed'
    if q.returncode:err=q.stderr.strip()[:500] or 'exit '+str(q.returncode)
    elif outs[0]!=outs[1]:err='independent process mismatch'
    else:
        vals=outs[0]['stdout'].split(',')
        if len(vals)!=len(metric):err='invalid record'
        else:
            row.update(dict(zip(metric,vals)))
            if k in (2,4) and c['mode']=='restart':
                assert row['frames']=='0' and int(row['rejection'])!=0
                status='unsupported_verified'
            else:
                assert row['frames']=='40' and row['rejection']=='0'
                status='mixed_pass'
    row.update(status=status,reason=err)
    return row,dict(args=args,results=outs)
# First cover every flag combination at 8 joints, then all larger topologies.
plan=sorted(itertools.product(precisions,range(1,5),range(96)),key=lambda q:(int(cases[q[2]]['joints']),q[2],q[1],q[0]))
rows=[]
with (r/'mixed-commands.jsonl').open('w') as logs,(r/'mixed.csv').open('w',newline='') as f,ThreadPoolExecutor(3) as pool:
    for row,cmd in pool.map(probe,plan):
        if not rows:
            writer=csv.DictWriter(f,fieldnames=list(row));writer.writeheader()
        writer.writerow(row);rows.append(row)
        print(json.dumps(cmd),file=logs)
        if len(rows)%64==0 or row['status']=='failed':
            f.flush();logs.flush()
            if len(rows)%64==0:print(len(rows),dict(Counter(o['status'] for o in rows)),flush=True)
            elif sum(o['status']=='failed' for o in rows)<=4:print(row,flush=True)
assert len(rows)==768 and all(sha(f)==h for f,h in inputs.items())
groups={};comparable=0;differences=[]
for p in precisions:
    for route in routes[1:]:
        active=[q for q in rows if q['precision']==p and q['route']==route]
        assert len({q['case'] for q in active})==96
        groups[p+'_'+route]=dict(Counter(q['status'] for q in active))
        for c in active:
            if c['mode']!='observe' or c['status']!='mixed_pass':continue
            key=fields[:-1]
            plain,=[q for q in active if q['mode']=='plain' and all(c[k]==q[k] for k in key)]
            if plain['status']!='mixed_pass':continue
            comparable+=1
            if c['state_hash']!=plain['state_hash']:differences.append((p,route,c['case']))
stats=dict(total=len(rows),cases_per_route_precision=96,repeats=2,frames_per_executed_case=40,by_route=groups,
           passed=sum(q['status']=='mixed_pass' for q in rows),unsupported_verified=sum(q['status']=='unsupported_verified' for q in rows),
           failed=sum(q['status']=='failed' for q in rows),observation_pairs=comparable,observation_differences=differences,
           upstream_equivalence=False,note='Mixed 96-cell input sweep with new peers. TGS does not implement PGS velocity restart. No speed comparison or original-scene oracle.')
(r/'mixed.json').write_text(json.dumps(stats,indent=2)+'\n')
print('mixed B03 coverage',json.dumps(stats),flush=True)
if (stats['passed'],stats['unsupported_verified'],stats['failed'],comparable)!=(672,96,0,192) or differences:sys.exit(3)
