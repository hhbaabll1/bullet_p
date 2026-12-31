from pathlib import Path

def transform(s):
    def one(a,b):
        nonlocal s
        if s.count(a)!=1: raise ValueError(('world',a[:100],s.count(a)))
        s=s.replace(a,b)
    lib='#include "BulletDynamics/ConstraintSolver/btSolverHooksInternal.h"\n'
    key='class btPhysXTgsBulletSolver : public btSequentialImpulseConstraintSolver'
    one(key,lib+Path(__file__).with_name('world.inc').read_text()+'\n'+key)
    a='    int jointRowCount() const {'
    one(a,'''    void notifyPrepared(const btContactSolverInfo& info)
    {
        if (btHook::Run* run=btHook::forSolver(this))
            btHook::siBegin(*run,m_tmpSolverBodyPool,m_tmpSolverNonContactConstraintPool,info,
                getActiveConstraintRowSolverGeneric()==getScalarConstraintRowSolverGeneric());
    }
'''+a)
    a='        solveGroupCacheFriendlyFinish(bodies.size() ? &bodies[0] : 0,'
    one(a,'        if (btHook::Run* run=btHook::forSolver(this)) btHook::siFinish(*run);\n'+a)
    a='    if(m_lifecycle.beginSubstep(dt)) solveSingleStep(dt);\n    else m_tgsStatus=m_lifecycle.getStatus();'
    one(a,'''    btHook::Run* hook=btHook::current;
    if (hook && hook->world==this && !hook->inside)
    {
        try
        {
            btHook::WorldScope scope(*hook,*this);
            try
            {
                if(m_lifecycle.beginSubstep(dt)) solveSingleStep(dt);
                else m_tgsStatus=m_lifecycle.getStatus();
            }
            catch (...) { scope.reject();throw; }
        }
        catch (const btHook::Abort& e)
        {
            m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,
                e.reason?e.reason:"solver hook rejected");
        }
        catch (...) { m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"solver extension failure"); }
    }
    else if(m_lifecycle.beginSubstep(dt)) solveSingleStep(dt);
    else m_tgsStatus=m_lifecycle.getStatus();''')
    a='    btPhysXTgsBulletSolver bullet(m_contactRouting, step);'
    one(a,a+'''
    btHook::Run* siRun=btHook::forWorld(this);
    if (siRun){siRun->solver=&bullet;siRun->mixed=true;}''')
    a='    {BodyState& state=bodies[i];state.body->setFlags(state.savedFlags);state.body->applyCentralForce(state.savedForce);state.body->applyTorque(state.savedTorque);}'
    one(a,a+'''
    // All shared forces and gyro flags are restored before a callback can refuse.
    if (siRun) bullet.notifyPrepared(getSolverInfo());''')
    a='            if (it<bulletIterations)\n                bullet.iterate(it,'
    one(a,'''            if (siRun) siRun->siPhase=step.isPositionIteration(it)?BT_HOOK_POSITION:BT_HOOK_VELOCITY;
'''+a)
    a='            bullet.iterate(iteration,collisionBodies,manifolds,bulletConstraints,'
    one(a,'''            if (siRun) siRun->siPhase=step.isPositionIteration(iteration)?BT_HOOK_POSITION:BT_HOOK_VELOCITY;
'''+a)
    return s
