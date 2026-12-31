"""Generate only a new overlay, an auditable unified diff and a separate test tripwire."""
from pathlib import Path
import sys,difflib,hashlib
import si,tgs,world
B,W,R=map(lambda p:Path(p).resolve(),sys.argv[1:])
S=Path(__file__).resolve().parent
assert not W.is_relative_to(B) and not R.is_relative_to(B)
root=W/'overlay'
root.mkdir()
delta=[]
crlf=set()
checks=[]
def source(file,expected=None):
    path=B/file
    data=path.read_bytes()
    h=hashlib.sha256(data).hexdigest()
    if expected and h!=expected: raise ValueError(f"unexpected frozen input {file}: {h}")
    checks.append(f"{h}  {path}\n")
    if b'\r\n' in data: crlf.add(file)
    return data.decode('utf8').replace('\r\n','\n')
def put(file,old,new):
    path=root/file
    path.parent.mkdir(parents=True,exist_ok=True)
    if not new.endswith('\n'):new+='\n'
    if file in crlf:
        old=old.replace('\n','\r\n')
        new=new.replace('\n','\r\n')
    path.write_text(new,encoding='utf8')
    delta.extend(difflib.unified_diff(old.splitlines(True),new.splitlines(True),fromfile="a/"+file if old else "/dev/null",tofile="b/"+file))
base='src/BulletDynamics/'
solver=base+'ConstraintSolver/'
for p in sorted((S/'api').glob('btSolverHooks*')):
    put(solver+p.name,'',p.read_text(encoding='utf8'))
p=solver+'btSequentialImpulseConstraintSolver.cpp'
old=source(p,'96e4655d0a4fd78db08a728fa83f078d05d5d37f0fdd57b5d613f43dcc23d5f3')
put(p,old,si.transform(old))
p=base+'Dynamics/btPhysXTgsDynamicsWorld.cpp'
old=source(p,'7e467f97a94ed947e784ffa71d854e365af06b38332792d3c4b35148c5a7cdd6')
put(p,old,world.transform(tgs.transform(old)))
p=base+'CMakeLists.txt'
old=source(p)
new=old
for suffix,extra in [('cpp','\tConstraintSolver/btSolverHooks.cpp'),('h','\tConstraintSolver/btSolverHooks.h\n\tConstraintSolver/btSolverHooksInternal.h')]:
    key='\tConstraintSolver/btSequentialImpulseConstraintSolver.'+suffix+'\n'
    assert new.count(key)==1
    new=new.replace(key,key+extra+'\n')
put(p,old,new)
(R/'solver-hooks.patch').write_text(''.join(delta),encoding='utf8')
# This negative-control translation unit is never included in the patch or release.
extra=source(solver+'btPhysXD6Constraint.cpp')
pos=extra.index('{',extra.index('void btPhysXD6Constraint::buildRows('))+1
(W/'trip.cpp').write_text('#include <cstdlib>\n'+extra[:pos]+'\n    if(std::getenv("BT_TRIP")) std::_Exit(87);\n'+extra[pos:],encoding='utf8')
(R/'host-inputs.sha256').write_text(''.join(checks))
print('generated hook overlay',len(delta),'patch lines')
