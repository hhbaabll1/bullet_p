#!/usr/bin/env python3
"""D6 FP study. The pressure fixture is copied and only the driver is instrumented.
Usage: python3 -B large.py /absolute/build /absolute/results
One 40-frame physical trace per run, no timing rankings.
"""
import array
import csv
import difflib
import gzip
import hashlib
import io
import json
import math
import os
from pathlib import Path
import shlex
import struct
import subprocess as sp
import sys

if not __debug__:
    raise SystemExit("Assertions required")
A=Path('/home/ai/wangky/physics/D6Adapter')
B=A/'build/d6-external-v2-step20-20261219-0346/release'
P=B/'pressure/bin'
D=P/'new'
O=A/'performance-v2/fixed/oracle.csv'
W,R=[Path(x)/'large' for x in sys.argv[1:]]
assert W.is_absolute() and R.is_absolute() and W!=R
os.umask(0o077)
W.mkdir()
R.mkdir()
os.chdir(W)
os.environ['LC_ALL']='C.UTF-8'
for name in ('LD_LIBRARY_PATH','LD_PRELOAD','CPATH','CPLUS_INCLUDE_PATH','D6FP_SHIFT','D6FP_PROJECT'):
    os.environ.pop(name,None)
provider=Path((P/'new.provider').read_text().strip())
assert provider.is_absolute() and provider.is_file()
driver=['direct','float','double']
modes=['plain','observe','warm','restart']
def dump(fn,v):
    (R/fn).write_text(json.dumps(v,indent=2,sort_keys=True,allow_nan=False)+'\n')
def sha(x):
    return hashlib.sha256(x).hexdigest()
def ph(p):
    return sha(p.read_bytes())
def read(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def table(fn,data):
    with (R/fn).open('x',newline='') as out:
        w=csv.DictWriter(out,list(data[0]))
        w.writeheader()
        w.writerows(data)
log=(R/'commands.jsonl').open('x')
def call(args,label,env=None):
    args=list(map(str,args))
    cmd=sp.run(args,cwd=W,env=env,capture_output=True,text=True,timeout=150)
    print(json.dumps(dict(label=label,argv=args,rc=cmd.returncode,stderr=cmd.stderr[-384:])),file=log,flush=True)
    if cmd.returncode:
        (R/'failed.log').write_text(cmd.stderr+'\n'+cmd.stdout)
        raise RuntimeError((label,cmd.returncode,cmd.stderr[-2000:]))
    return cmd.stdout

# The static reference body moves with the entire assembly. No frame in local
# space, mass, inertia, load, or solver setting depends on the translation.
init=r"""
#ifdef ORIGINAL_DIRECT
        auto& fpBodies=world.scene.bodies;
#else
        REQUIRE_FP(!r.ipc);
        auto& fpBodies=world.bodies;
#endif
        const char* raw=std::getenv("D6FP_SHIFT");
        const double off=raw ? std::strtod(raw,nullptr) : 0.0;
        const bool project=std::getenv("D6FP_PROJECT")!=nullptr;
        REQUIRE_FP(!project || sizeof(btScalar)==8);
        REQUIRE_FP(fpBodies.size()==size_t(z.n+1));
        for(size_t i=0;i<fpBodies.size();++i){
            auto& b=*fpBodies[i];
            REQUIRE_FP(double(b.getCenterOfMassPosition().x())==double(i));
            if(off!=0.0){
                btTransform t=b.getCenterOfMassTransform();
                t.getOrigin().setX(btScalar(double(i)+off));
                b.setCenterOfMassTransform(t);
                b.setInterpolationWorldTransform(t);
            }
            REQUIRE_FP(double(b.getCenterOfMassPosition().x())==double(i)+off);
        }
"""
project=r"""
            // Diagnostic only. The scene has no contacts. Perturb only the X
            // component of each dynamic COM after both phases and integration.
            // No setter with side effects, no interpolation/velocity reset.
            if(project){
                for(size_t i=1;i<fpBodies.size();++i){
                    auto& b=*fpBodies[i];
                    auto& p=b.getWorldTransform().getOrigin();
                    volatile float x=static_cast<float>(p.x());
                    p.setX(btScalar(x));
                }
            }
"""
cc=json.loads((D/'compile_commands.json').read_text())
paths=[D/'compile_commands.json',P/'new.provider',provider,O,A/'performance-v2/fixed/run.py']
recipes=[]
for kind in driver:
    tag='matrix_'+kind
    target='CMakeFiles/'+tag+'.dir/'
    q,=[x for x in cc if target in x.get('command','') or target in x.get('output','')]
    cwd=Path(q['directory'])
    src=(cwd/q['file']).resolve(strict=True)
    link=D/(target+'link.txt')
    exe=D/tag
    paths.extend([src,exe,link])
    if not recipes:
        original=src.read_text()
        code=original
        for marker,insert in [('        Run world(r,z);',init),('            world.step();',project)]:
            assert code.count(marker)==1,marker
            code=code.replace(marker,marker+insert)
        assert 'z.n<=256' in code
        (W/'matrix.cpp').write_text(code)
        (R/'driver.patch').write_text(''.join(difflib.unified_diff(original.splitlines(True),code.splitlines(True),'pressure/matrix.cpp','probe/matrix.cpp')))
    assert src.read_text()==original
    cmd=q['arguments'] if 'arguments' in q else shlex.split(q['command'])
    obj=W/(tag+'.o')
    out=W/tag
    cmd=list(cmd)
    oldobj=cmd[cmd.index('-o')+1]
    cmd[cmd.index('-o')+1]=str(obj)
    cmd[cmd.index(q['file'])]=str(W/'matrix.cpp')
    assert '-c' in cmd and not set(cmd)&{'-MD','-MMD','-MF','-save-temps'}
    lnk=shlex.split(link.read_text())
    lnk=[x for x in lnk if not x.startswith('-Wl,--dependency-file')]
    lnk[lnk.index('-o')+1]=str(out)
    ix,=[i for i,x in enumerate(lnk) if x==oldobj or x.endswith(target+'matrix.cpp.o')]
    lnk[ix]=str(obj)
    assert not any(x.startswith('@') for x in lnk)
    for i,x in enumerate(lnk):
        if x.endswith('.a') and not x.startswith('-'):
            paths.append((cwd/x).resolve(strict=True))
            lnk[i]=str(paths[-1])
    recipes.append((tag,cmd,lnk))
inputs={str(x):ph(x) for x in sorted(set(paths))}
dump('inputs.json',inputs)
for name,compile_,link_ in recipes:
    call(compile_,name+'.compile')
    call(link_,name+'.link')
print('compiled pristine sources with test-driver modifications',flush=True)
dump('binaries.json',{name:ph(W/name) for name,*a in recipes})

# Write full-precision state to temporary files. Hash the raw bytes, not the
# single-precision projection used by the upstream digest.
traces=[]
framefile=gzip.open(R/'frames.csv.gz','xt',compresslevel=3,newline='')
fw=csv.writer(framefile)
fw.writerow(['trial','engine','frame','ready','pseeds','vseeds','nonzero','digest','state_sha256'])
def run(kind,case,off,index,bare=False,base=None):
    n,chain,mixed,scale,mode=case
    actual='double' if kind=='project' else kind
    program=(D if bare else W)/('matrix_'+actual)
    tmp=W/'tmp.bin'
    env=os.environ.copy()
    if not bare:env['D6FP_SHIFT']=str(off)
    if kind=='project':env['D6FP_PROJECT']='1'
    name=('base_' if bare else '')+kind
    cmd=[program,0,'-' if actual=='direct' else provider,'-',*case,1,tmp]
    out=call(cmd,str(index)+':'+name,env)
    lines=list(csv.reader(io.StringIO(out)))[1:]
    assert len(lines)==40 and all((int(r[0]),int(r[1]))==(0,t+1) for t,r in enumerate(lines))
    data=tmp.read_bytes()
    stride=(25*n+13)*8
    assert len(data)==40*stride
    sig=[tuple(r[3:]) for r in lines]
    seed=[r[3:7] for r in lines]
    for j,row in enumerate(lines):
        fw.writerow([index,name,j+1,*row[3:],sha(data[j*stride:(j+1)*stride])])
    traces.append(dict(trial=index,engine=name,trace_sha=sha(data),seed_sha=sha(str(seed).encode()),
                       checksum=lines[-1][-1],matched_unmodified=int(base is not None)))
    if base is not None:
        assert data==base[0] and sig==base[1],(index,name,'zero-offset binary or frame digest mismatch')
    return data,sig

fp=struct.Struct('f')
def f32(x):return fp.unpack(fp.pack(x))[0]
def compare(x,y,n,shadow=False):
    d=25*n+13
    peak=vel=rot=spin=imp=adj=rel=dx=dy=dz=0.
    first=first_dx=first_x_off=first_same=0
    first_body=first_component=peak_i=peak_t=-1
    xx=memoryview(x[0]).cast('d')
    yy=memoryview(y[0]).cast('d')
    if shadow:
        f=[xx[0]+i for i in range(n+1)]
        start=f[:]
    residual=delta=round_once=0.
    sumsq=sumdiff=0.
    seeds_equal=all(a[:4]==b[:4] for a,b in zip(x[1],y[1]))
    for t in range(40):
        begin=t*d
        end=begin+13*(n+1)
        previous=0.
        static=xx[begin]-yy[begin]
        for i,j in enumerate(range(begin,end,13)):
            if not first:
                for u in range(13):
                    if xx[j+u]!=yy[j+u]:
                        first,first_body,first_component=t+1,i,u
                        break
            ex=xx[j]-yy[j]
            diff=abs(ex)
            if diff>dx:
                dx=diff
                peak_i=i
                peak_t=t+1
            if diff>0 and not first_dx:first_dx=t+1
            if diff>1e-5 and not first_x_off:first_x_off=t+1
            if i:
                adj=max(adj,abs(ex-previous))
                rel=max(rel,abs(ex-static))
            previous=ex
            dy=max(dy,abs(xx[j+3]-yy[j+3]))
            dz=max(dz,abs(xx[j+6]-yy[j+6]))
            vel=max(vel,abs(xx[j+1]-yy[j+1]),abs(xx[j+4]-yy[j+4]),abs(xx[j+7]-yy[j+7]))
            spin=max(spin,abs(xx[j+2]-yy[j+2]),abs(xx[j+5]-yy[j+5]),abs(xx[j+8]-yy[j+8]))
            u=xx[j+9:j+13];v=yy[j+9:j+13]
            nu=sum(z*z for z in u)**-.5
            nv=sum(z*z for z in v)**-.5
            if sum(a*b for a,b in zip(u,v))<0:nv=-nv
            rot=max(rot,4*math.asin(min(1,.5*math.sqrt(sum((a*nu-b*nv)**2 for a,b in zip(u,v))))))
            if shadow:
                # Accumulate increments observed in the free-running FP64 trace
                # using binary32 additions, with zero feedback to either solver.
                dd=yy[j]-(yy[j-d] if t else start[i])
                f[i]=f32(f[i]+f32(dd))
                residual=max(residual,abs(f[i]-xx[j]))
                delta=max(delta,abs(f[i]-yy[j]))
                round_once=max(round_once,abs(f32(yy[j])-xx[j]))
                sumsq+=ex*ex
                sumdiff+=(f[i]-xx[j])**2
        for k in range(end,begin+d):
            di=abs(xx[k]-yy[k])
            imp=max(imp,di)
            if not first and di:
                first,first_body,first_component=t+1,(k-end)//12,13+(k-end)%12
        peak=max(dx,dy,dz)
        if not first_same and (max(peak,rot)>1e-5 or max(vel,spin)>1e-4 or imp>2e-5):
            first_same=t+1
    return dict(max_position=peak,dx=dx,dy=dy,dz=dz,dv=vel,domega=spin,dangle=rot,dimpulse=imp,
                adjacent_gap_x=adj,anchor_gap_x=rel,peak_body_x=peak_i,peak_frame_x=peak_t,
                first_difference=first,first_index=first_body,first_component=first_component,
                first_x_difference=first_dx,first_x_outside=first_x_off,first_off=first_same,
                seed_match=int(seeds_equal),physical=int(not first_same),
                shadow_vs_source=residual if shadow else '',shadow_vs_double=delta if shadow else '',
                final_round_vs_source=round_once if shadow else '',
                shadow_rms_ratio=math.sqrt(sumdiff/sumsq) if shadow and sumsq else '')

# Also compare each translated physical trajectory to its own zero-shift
# trajectory. Subtract the common shift only from the position coordinate.
def moved(base,shifted,n,off):
    a=memoryview(base[0]).cast('d')
    b=memoryview(shifted[0]).cast('d')
    stride=25*n+13
    m=v=0.
    for t in range(40):
        for i in range(n+1):
            j=t*stride+13*i
            m=max(m,abs((b[j]-off)-a[j]))
            v=max(v,abs(b[j+1]-a[j+1]))
    return m,v

cells=read(O)
assert len(cells)==96
def case_of(q):
    return (int(q['joints']),int(q['topology']=='chain'),int(q['preprocessing']=='improved-slerp'),int(q['scaled']),modes.index(q['mode']))
grid={case_of(q):i for i,q in enumerate(cells)}
assert len(grid)==96
pressure=[(n,1,0,0,2) for n in [1,256]]
controls={(n,chain,0,scale,0) for n in [1,8,32,64,128,256] for chain in [0,1] for scale in [0,1]}
order=list(grid)+pressure+sorted(controls-set(grid))
trial=0
raw=[]
comparisons=[]
shifted=[]
suite=[]
verif=[]
for case in order:
    n,chain,mixed,scale,mode=case
    offsets=[0]
    if case in controls:
        offsets+=list(dict.fromkeys(v for v in [8,32,64,128,256,-n/2,128-n] if v!=0))
    for off in offsets:
        trial+=1
        meta=dict(trial=trial,case=grid.get(case,-1),grid=int(case in grid and off==0),
                  control=int(case in controls),pressure=int(case in pressure),topology='chain' if chain else 'islands',
                  joints=n,scaled=scale,preprocessing='improved-slerp' if mixed else 'legacy',
                  mode=modes[mode],shift=off,end_x=n+off,centered=int(off==-n/2),end_at_128=int(off==128-n))
        suite.append(meta)
        if not off:
            # Same solver, unmodified original pressure binaries vs diagnostic.
            ref={}
            for label in driver:
                old=run(label,case,0,trial,bare=True)
                ref[label]=run(label,case,off,trial,base=old)
                verif.append(dict(**meta,engine=label,exact=1))
            if case in grid:
                assert ref['direct'][1][-1][-1]==cells[grid[case]]['state_checksum'],case
            current=ref.copy()
            current['project']=run('project',case,off,trial)
            ref['project']=current['project']
        else:
            current={label:run(label,case,off,trial) for label in driver+['project']}
        for name in current:
            tx,tv=moved(ref[name],current[name],n,off)
            shifted.append(dict(**meta,engine=name,translation_dx=tx,translation_dvx=tv))
        metrics={}
        for label in ['float','double','project']:
            use=current[label]
            row=compare(current['direct'],use,n,shadow=(label=='double'))
            comparisons.append(dict(**meta,engine=label,**row))
            metrics[label]=row
        d,p=metrics['double'],metrics['project']
        raw.append(dict(**meta,free_dx=d['dx'],projected_dx=p['dx'],
                        free_dv=d['dv'],projected_dv=p['dv'],
                        free_dimpulse=d['dimpulse'],projected_dimpulse=p['dimpulse'],
                        free_first_off=d['first_off'],projected_first_off=p['first_off'],
                        no_feedback_dx=d['shadow_vs_source'],final_round_dx=d['final_round_vs_source'],
                        free_inside=d['physical'],projected_inside=p['physical'],
                        free_seeds=d['seed_match'],projected_seeds=p['seed_match']))
        if trial%20==0:print('done',trial,'driver runs',len(traces),flush=True)

framefile.close()
log.close()
for fn,data in [('trials',suite),('traces',traces),('zero',verif),('compare',comparisons),
                ('interventions',raw),('translation',shifted)]:
    table(fn+'.csv',data)
matrix=[x for x in raw if x['grid']]
assert len(matrix)==96
def summarize(v):
    old_out=[x for x in v if not x['free_inside']]
    return dict(total=len(v),outside_free=len(old_out),
                outside_projected=sum(1-x['projected_inside'] for x in v),
                reduced=sum(x['projected_dx']<x['free_dx'] for x in v),
                increased=sum(x['projected_dx']>x['free_dx'] for x in v),
                recovered=sum(x['projected_inside'] for x in old_out),
                newly_outside=sum(1-x['projected_inside'] for x in v if x['free_inside']),
                free_seed_drift=sum(1-x['free_seeds'] for x in v),
                projected_seed_drift=sum(1-x['projected_seeds'] for x in v),
                free_peak_x=max(x['free_dx'] for x in v),
                projected_peak_x=max(x['projected_dx'] for x in v),
                free_peak_dv=max(x['free_dv'] for x in v),
                projected_peak_dv=max(x['projected_dv'] for x in v),
                no_feedback_peak_x=max(x['no_feedback_dx'] for x in v),
                final_round_peak_x=max(x['final_round_dx'] for x in v))
def sel(n,c,s):
    return [x for x in raw if x['control'] and x['topology']==c and x['joints']==n and x['scaled']==s]
changes=[]
for n in [1,8,32,64,128,256]:
    for topology in ['islands','chain']:
        for scale in [0,1]:
            v=sel(n,topology,scale)
            assert {0,8,32,64,128,256,-n/2,128-n}=={x['shift'] for x in v}
            trans={str(x['shift']):x for x in v}
            changes.append(dict(joints=n,topology=topology,scaled=scale,
                x0=v[0]['free_dx'],x256=trans['256']['free_dx'],
                xcentered=next(x['free_dx'] for x in v if x['centered']),
                xfixed128=next(x['free_dx'] for x in v if x['end_at_128']),
                **summarize(v)))
table('shift_summary.csv',changes)
v=[x for x in comparisons if x['grid'] and x['engine']=='float']
assert len(v)==96
summary=dict(
    inputs_identical=inputs=={str(x):ph(x) for x in sorted(set(paths))},
    trials=trial,programs=len(traces),zero_checks=len(verif),
    unmodified_zero_binary_and_counts='exact',
    float_grid_failures=[x['case'] for x in v if not x['physical'] or not x['seed_match']],
    original96=summarize(matrix),
    outside_free=[x['case'] for x in matrix if not x['free_inside']],
    outside_projected=[x['case'] for x in matrix if not x['projected_inside']],
    pressure=[x for x in raw if x['pressure']],
    controls=summarize([x for x in raw if x['control']]),
    by_offset={str(s):summarize([x for x in raw if x['control'] and x['shift']==s]) for s in [0,8,32,64,128,256]},
    fixed_endpoint=summarize([x for x in raw if x['control'] and x['end_at_128']]),
    centered=summarize([x for x in raw if x['control'] and x['centered']]),
    translation_max={p:max(x['translation_dx'] for x in shifted if x['engine']==p) for p in ['direct','float','double','project']},
    conventions=dict(frames=40,warmup=8,samples=1,first_frame_index=1,case_index=0,
        thresholds=dict(position=1e-5,angle=1e-5,velocity=1e-4,angular_velocity=1e-4,impulse=2e-5),
        seeds='frame-by-frame counts only (ready, position, velocity, nonzero)',
        project='only dynamic COM world X rounds to float after frame, before observation and subsequent step',
        shadow='observed free FP64 increments, fp32(previous+fp32(delta)), no feedback',
        zero='binary full frame states + impulses, seeds, digest, excluding elapsed time',
        indices='first_component 0..12 body px vx wx py vy wy pz vz wz qx qy qz qw, 13..24 joint phase pairs',
        gaps='max X difference of differences. adjacent is i relative to i-1, anchor is i relative to static 0',
        limitations='single physical replay only. Diagnostic projection is not an acceptance route. It changes feedback and may change cache behavior.'))
assert summary['inputs_identical']
dump('summary.json',summary)
size=sum(p.stat().st_size for p in R.rglob('*') if p.is_file())
print('LARGE',trial,len(traces),summary['original96'],'bytes',size,flush=True)
assert size<15_000_000
