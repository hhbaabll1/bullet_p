"""Read pinned functions. The input trees are never written."""
from pathlib import Path
import hashlib,sys,difflib
out,p=map(Path,sys.argv[1:])
d=p/'D6/bullet/PhysX D6'
def pinned(n,h):
    f=d/n
    if hashlib.sha256(f.read_bytes()).hexdigest()!=h:raise ValueError(n)
    return f.read_text()
mass=pinned('btPhysXMassSolver.cpp','7ab3e9d85f7156089083f891a6209272afdf7da2a290733709fc15986236a23f')
stored=pinned('btPhysXStoredImpulse.cpp','bdd6385af3e150165d57481204bcbc7973d97775a4aefdf0a077a04af360ffa8')
pinned('btPhysXStoredImpulseKernels.h','373eeaff5fd9d662224e718084482a27f47b695fd93ecec265a62301125ff2e9')
# Unit native must be the linked implementation. Verify compatibility first.
n='src/BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.cpp'
def native(root):
    s=(root/n).read_text()
    i=s.index('static btScalar gResolveSingleConstraintRowGeneric_scalar_reference(')
    return s[i:s.index('\n}',i)+2]
assert native(p/'D6/bullet/bullet3-master')==native(p/'bullet_p')
diff=[]
def emit(n,before,after):
    diff.extend(difflib.unified_diff(before.splitlines(True),after.splitlines(True),n,'adapted/'+n))
    return after
def sub(s,a,b):
    if s.count(a)!=1:raise RuntimeError(a)
    return s.replace(a,b)
# Pass the plan's exact factors by value. Ownership/filtering is done by SI.
s=mass[mass.index('btVector3 linearResponse'):mass.index('struct RowKernelScope')]
q=sub(s,'bool endB)','bool endB,Scale s)')
q=sub(q,'    const auto s=scaleOf(row);\n','')
q=sub(q,'btScalar impulse)','btScalar impulse,Scale s)')
q=q.replace('linearResponse(row,a,false)','linearResponse(row,a,false,s)').replace('linearResponse(row,b,true)','linearResponse(row,b,true,s)')
q=sub(q,'thread_local btSingleConstraintRowSolver nativeGenericRow=nullptr;\n','')
q=sub(q,'const btSolverConstraint& row)','const btSolverConstraint& row,Scale s)')
q=q[:q.index('    if(!row.m_originalContactPoint)')]+q[q.index('    btScalar delta='):]
q=sub(q,'applyScaled(a,b,row,delta)','applyScaled(a,b,row,delta,s)')
body=emit('btPhysXMassSolver.cpp',s,q)
# Use the original replay even when RHS and old impulse are both nonzero.
# Pass the active function directly instead of replacing the world callback.
s=stored[stored.index('btScalar storedScalarReplay(btSolverBody& a'):stored.index('btScalar storedJointRow(btSolverBody& a')]
q=sub(s,'const btSolverConstraint& row)','const btSolverConstraint& row,btSingleConstraintRowSolver native)')
q=q[:q.index('    const auto* frame')]+q[q.index('    const btScalar oldImpulse'):]
q=q.replace('frame->native(','native(')
body+=emit('btPhysXStoredImpulse.cpp',s,q)
(out/'row-source.patch').write_text(''.join(diff))
(out/'source.inc').write_text('// Altered D6 bridge code. See row-source.patch and BULLET-LICENSE.txt.\n'+body)
