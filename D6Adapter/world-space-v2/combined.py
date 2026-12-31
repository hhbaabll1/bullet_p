"""Repeat 22.3 with an absolute XYZ scene and static bodies. Inputs use doubles on both ABIs."""
from pathlib import Path
import os,subprocess as sp,csv,json
assert __debug__
S3,R3,W,R=[Path(os.environ[k]) for k in ['S3','R3','W','R']]
sp.run(['python3',S3/'fixture.py','release'],check=True)
sp.run(['python3',S3/'gate.py','release'],check=True)
for f in ('on.csv','off.csv','stress.csv','summary.json'):
    assert (R3/'budget-release'/f).read_bytes()==(R/'budget-release'/f).read_bytes()
q=W/'release/budget'
out=R/'budget-release'
t=(q/'fixture.cpp').read_text().replace('#include <d6block/solve.hpp>','#include <d6block/solve.hpp>\n#include <d6space/origin.hpp>')
def edit(a,b):
    global t
    assert t.count(a)==1
    t=t.replace(a,b)
edit('    int i=0;\n    for(auto& r:rigs){','''    const double dx=std::stod(std::getenv("D6_DISTANCE"));
    const d6space::Point offset{dx,-.5*dx,.125*dx};
    const d6space::Origin app(offset);
    int i=0;
    for(auto& r:rigs){''')
edit('            w.addRigidBody(&b,1,0);','''            app.place(b,offset);
            REQUIRE(app.position(b).x==dx);
            w.addRigidBody(&b,1,0);''')
edit('const btVector3 x=b.getCenterOfMassPosition(),v=b.getLinearVelocity();','''const auto pos=app.position(b);
                REQUIRE(pos.y==offset.y && pos.z==offset.z);
                const btVector3 x(btScalar(pos.x-dx),0,0),v=b.getLinearVelocity();''')
(q/'combo.cpp').write_text(t)
import shlex
dst=(out/'combined.csv').open('w')
print('precision,mode,distance,peak_x,gap,peak_v,point,fixed,d6,si,tgs,overlap',file=dst)
for p in ('float','double'):
    cmd=shlex.split((out/f'fixture-{p}.cmd').read_text())
    cmd[cmd.index(str(q/'fixture.cpp'))]=str(q/'combo.cpp')
    cmd[-1]=str(q/('combo-'+p))
    sp.run(cmd,check=True)
    for mode in range(4):
        ref=None
        for dx in (0,2048,-2048,1048576,-1048576):
            result=sp.run([cmd[-1],W/'release/install/lib/libD6Build.so.2','3',str(mode),'2'],text=True,capture_output=True,check=True,
                          env=dict(os.environ,D6_ENABLE_BLOCK='1',D6_DISTANCE=str(dx)))
            a,b=list(csv.reader(result.stdout.splitlines()))
            assert a[1:11]==b[1:11] and a[8:11]==['32','48','6']
            ctr=result.stderr.splitlines()
            assert len(ctr)==2 and ctr[0]==ctr[1]
            assert int(ctr[0].split()[2])==(640 if mode==3 else 320)
            assert float(ctr[0].split()[-1])<=1e-5
            assert float(a[2])<=1e-4 and float(a[3])<=1e-4 and float(a[4])<=5e-3
            if not dx:ref=a
            else:
                assert a[4:11]==ref[4:11]
                assert max(abs(float(a[k])-float(ref[k])) for k in (2,3))<1e-5
            print(p,mode,dx,*a[2:11],sep=',',file=dst)
print('22.3 retained and 40 same-world combined runs passed')
