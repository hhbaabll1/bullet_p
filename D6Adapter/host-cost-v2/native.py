"""Relink existing public host fixtures against all three archives. Never run in the upstream tree."""
import subprocess as sp,shlex,csv,os,re,json,hashlib
from pathlib import Path
A=Path(os.environ['A']);J=Path(os.environ['J']);O=Path(os.environ['O']);L=Path(os.environ['L'])
B=A.parent/'bullet_p/build/native-complex-20261215'
out=O/'native';out.mkdir()
names=set(('ConstraintInterface DistanceConstraint PhysXFixedConstraint PhysXPrismaticConstraint '
'PhysXRevoluteConstraint OrdinaryJointTgs PhysXTgsWorld PhysXContactHybrid PhysXExtendedContactTgs '
'PhysXContactScene PhysXReports PhysXShapePairs PhysXCpuScene PhysXCcd PhysXRuntime PhysXLifecycle '
'PhysXArticulationHybrid PhysXArticulationCache PhysXGeometry PhysXLegacy').split())
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
for p in ('float','double'):
    src=B/p/'test'; seen=set();count=0;changes=0
    d=J/('native-'+p);d.mkdir(exist_ok=True)
    with (out/(p+'.csv')).open('w',newline='') as log,(out/(p+'.log')).open('w') as diag:
        writer=csv.writer(log);writer.writerow(['target','test','stock','base','new'])
        for link in sorted(src.glob('*/CMakeFiles/Test_*.dir/link.txt')):
            base=link.parents[2]; target=link.parent.name[:-4]
            if target[5:] not in names:continue
            args=shlex.split(link.read_text())
            objects=[(base/q).resolve() for q in args if q.endswith('.o')]
            assert objects and all(f.is_relative_to(src.resolve()) and f.exists() for f in objects)
            seen.add(target[5:])
            commands=[]
            for line in (base/'CTestTestfile.cmake').read_text().splitlines():
                if line.startswith('add_test('):
                    test,exe,*extra=shlex.split(line[9:-1])
                    if Path(exe).name==target:
                        assert all(re.fullmatch('[a-zA-Z0-9_.+-]+',x) and '..' not in x for x in extra),extra
                        commands.append((test,extra))
            assert commands,target
            binaries=[]
            for tag,root in [('stock',None),('base',L/'release'),('new',J/'release')]:
                binary=d/(target+'-'+tag)
                libs=[B/p/'src'/k/('lib'+k+'.a') for k in ['BulletDynamics','BulletCollision','LinearMath']]
                if root:
                    for n in range(2):libs[n]=root/'install/host/lib'/p/libs[n].name
                cmd=['c++','-O3','-DNDEBUG',*objects,*libs,'-pthread','-ldl','-o',binary]
                print(shlex.join(map(str,cmd)),file=diag,flush=True)
                sp.run(cmd,cwd=d,check=True,stdout=diag,stderr=diag)
                binaries.append(binary)
            for test,extra in commands:
                states=[]
                for exe in binaries:
                    run=sp.run([exe,*extra],cwd=d,capture_output=True,timeout=75)
                    states.append(run.returncode)
                    if run.returncode:print(test,exe.name,run.returncode,(run.stdout+run.stderr)[-500:],file=diag)
                writer.writerow([target,test,*states]);count+=1
                changes+=int(len(set(states))!=1)
            print(target,len(commands),file=diag,flush=True)
    print(p,len(seen),count,'changed',changes,'missing',sorted(names-seen),flush=True)
    assert not changes
