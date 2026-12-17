#!/usr/bin/env python3
"""Re-run the observable SI cases and check signed impulses independently."""
from collections import defaultdict
from pathlib import Path
import itertools, json, math, re, subprocess, sys

if not __debug__:
    raise SystemExit("Please run without -O")
A=Path(__file__).resolve().parents[1]
tag=sys.argv[1]
assert re.fullmatch(r"step13-[a-zA-Z0-9_-]+",tag)
W=A/'build'/tag
R=A/'results'/tag
assert R.resolve()==R and W.resolve()==W
out=R/'pgs'
out.mkdir()
so=W/'install/prep/lib/libD6Prep.so.1.0.0'
joint_rows=dict(Point2Point=3,Hinge=5,Slider=4,Fixed=6,Generic6Dof=1,ContactFriction=0)
routes=('connector','referenced')
header=('case registration trial groups iteration shared_body d6_rows joint_rows normals tangents '
        'd6_Jx d6_Jy native_Jy friction_Jx delta_vx delta_vy')
def close(a,b):
    assert math.isclose(a,b,abs_tol=3e-5,rel_tol=3e-5),(a,b)

def check(key,rows):
    kind,route,trial=key
    contact=kind=='ContactFriction'
    assert 2<=len(rows)<=32 and route in routes
    for i,r in enumerate(rows):
        group,it,shared,nd,nj,nn,nf=map(int,r[:7])
        assert (group,it)==(1,i) and shared>=0 and shared==int(rows[0][2])
        assert (nd,nj,nn,nf)==(1+int(contact),joint_rows[kind],int(contact),2*int(contact))
        dx,dy,jy,fx,vx,vy=map(float,r[7:])
        close(dx+fx,vx)
        close(dy+jy,vy)
    sign=-1 if trial=='negative' else 1
    if contact:
        mu=0 if trial=='load' else .5
        close(jy,.25)
        close(fx,-sign*mu*jy)
        close(vx,sign*(.5-mu*.25)/1.5)
        close(dy,-.25)
        close(dx,sign*.5-vx/2)
        close(vy,0)
        if mu:
            assert abs(fx-float(rows[0][10]))>.01
    else:
        u=-1 if trial=='load' else 0
        bias=1 if trial=='passive' else 0
        close(vy,(8*sign+u+bias)/4)
        close(dy,8*sign-2*vy)
        close(jy,u-vy+bias)
        close(fx,0)
        close(dx,0)
    if trial in ('positive','negative'):
        assert abs(dy-float(rows[0][8]))>.01 and abs(jy-float(rows[0][9]))>.01

summary={}
for m in ('float','double'):
    run=subprocess.run([W/m/'native_pgs',so,'all'],cwd=out,capture_output=True,text=True)
    (out/(m+'.log')).write_text(run.stdout+run.stderr)
    assert run.returncode==0,(m,run.stderr[-512:])
    samples=defaultdict(list)
    passed=set()
    unloaded={}
    for line in run.stdout.splitlines():
        rec=line.split()
        if rec[0]=='sweep':
            assert len(rec)==17
            samples[tuple(rec[1:4])].append(rec[4:])
        elif rec[0]=='pgs_pass':
            n=134 if rec[1]=='Generic6Dof' else 133
            assert rec[3:]==[f'trials={n-127}',f'observed={n}',f'stock={n}']
            passed.add(tuple(rec[1:3]))
        elif rec[0]=='rolling':
            unloaded[rec[1],rec[2]]=int(rec[3].split('=')[1])
    assert passed==set(itertools.product(joint_rows,routes))
    for route in routes:
        assert unloaded[route,'trace=0']==unloaded[route,'trace=1']
    expected=set(itertools.product(joint_rows,routes,('positive','negative','load')))
    expected.update(('Generic6Dof',route,'passive') for route in routes)
    assert set(samples)==expected
    with (out/(m+'.tsv')).open('w') as f:
        print(*header.split(),sep='\t',file=f)
        for key,rows in sorted(samples.items()):
            check(key,rows)
            for row in rows: print(*key,*row,sep='\t',file=f)
    # Negative controls use disposable data only.
    for index in (0,2,8):
        key=('Hinge','connector','positive')
        bad=[r.copy() for r in samples[key]]
        bad[-1][index]=str(1+float(bad[-1][index])) if index==8 else str(1+int(bad[-1][index]))
        try:check(key,bad)
        except AssertionError:pass
        else:raise AssertionError('corruption not detected')
    record=dict(cases=list(joint_rows),per_registration_steps=5*133+134,
                observed_steps=2*(5*133+134),stock_steps=2*(5*133+134),
                captured_first_steps=len(samples),captured_sweeps=sum(map(len,samples.values())),
                unloaded_point_steps={r:unloaded[r,'trace=1'] for r in routes},
                negative_controls=['group_count','shared_body','impulse'])
    summary[m]=record
    print(f"{m}: PASS 6 native pairs x 2 registrations, {len(samples)} first-step traces, "
          f"{record['captured_sweeps']} sweeps, 1598 observed and 1598 stock steps, 3 negative controls")
(out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
