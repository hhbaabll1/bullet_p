"""Layer the generic preparation hooks over the pinned Step 5 build copy."""
from pathlib import Path
import difflib,sys,shutil
import si,tgs
w=Path(sys.argv[1]).resolve()
root=w/'overlay/src/BulletDynamics'
assert (w/'solver-hooks.patch').is_file() and not (w/'preparation.patch').exists()
files={'ConstraintSolver/btSolverHooks.cpp':lambda s:s+'\nunsigned btBackendPreparationVersion(){return 0x00020000u;}\n',
       'ConstraintSolver/btSequentialImpulseConstraintSolver.cpp':si.transform,
       'Dynamics/btPhysXTgsDynamicsWorld.cpp':lambda s:tgs.transform(si.world(s)),
       'ConstraintSolver/btBackendPreparation.h':lambda s:Path(__file__).with_name('btBackendPreparation.h').read_text()}
diff=[]
for n,f in files.items():
    p=root/n
    old=p.read_text() if p.exists() else ''
    new=f(old)
    diff.extend(difflib.unified_diff(old.splitlines(True),new.splitlines(True),
        ('a/src/BulletDynamics/'+n if old else '/dev/null'),'b/src/BulletDynamics/'+n))
    p.write_text(new)
dest=w/'runtime/include/BulletDynamics/ConstraintSolver'
dest.mkdir(parents=True)
for h in ['btBackendPreparation.h','btSolverHooks.h']:
    shutil.copyfile(root/'ConstraintSolver'/h,dest/h)
(w/'preparation.patch').write_text(''.join(diff))
