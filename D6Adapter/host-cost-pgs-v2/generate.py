"""Generate private, ABI neutral non-observing paths from the pinned stock implementation."""
from pathlib import Path
import re
def once(text,a,b):
    if text.count(a)!=1:raise ValueError((a,text.count(a)))
    return text.replace(a,b)
def region(t,left,right):
    a=t.index(left)
    return t[a:t.index(right,a)]
def provider(t):
    t=once(t,'namespace btBackendDetail {','#include "providers.hpp"\nnamespace btBackendDetail {')
    t=once(t,'btTypedConstraint* last=nullptr;', 'btIdle::Providers negative;\n        btTypedConstraint* last=nullptr;')
    return once(t,'                extension=dynamic_cast<btBackendPreparation*>(owner);','                extension=negative.find(owner);')
def si(text,original):
    # SI also writes cache.groupScaled. Keep its implementation distinct
    # from the TGS helper to avoid weak symbol coalescing across units.
    s=provider(text).replace('btBackendDetail','btSIBackendDetail')
    # Keep ordinary iteration/group code away from the stack frame and
    # register pressure of the two-phase path. Preserve the virtual calls.
    def isolation(s,method,at,replacement):
        start=s.index(at,s.index('btSequentialImpulseConstraintSolver::'+method+'('))
        end=s.index('\n}',start)
        slow=s[start:end]
        return s[:start]+replacement+'''
    auto extended=[&]() __attribute__((noinline)) -> btScalar {
'''+slow+'''
    };
    return extended();'''+s[end:]
    start=original.index('btScalar btSequentialImpulseConstraintSolver::solveSingleIteration(')
    first=original.index('\tbtScalar leastSquaresResidual =',start)
    fast=original[first:original.index('\n}',first)]
    s=isolation(s,'solveSingleIteration','\tif (hookRun && hookRun->si.rows.size()', '''
    if (!hookRun && !programs && !btModeOne::group) {
        D6HC_MARK(2);
'''+fast+'''
    }
    D6HC_MARK(3);''')
    # Check the real solver pool after any setup override, including
    # prepared programs that never requested a public observer.
    block=original[original.index('btScalar btSequentialImpulseConstraintSolver::solveGroupCacheFriendlyIterations('):]
    block=region(block,'\t\tfor (int iteration = 0;', '\n\treturn 0.f;')
    assert block.rstrip().endswith('}')
    block=block.rstrip()[:-1]
    pre='''        if (!btHook::forSolver(this) && !btModeOne::group && !btRowDetail::Scope::head() &&
            btIdle::ordinaryPool(m_tmpSolverNonContactConstraintPool)) {
'''+block+'''
            return 0.f;
        }'''
    mark='\t\tbtSIBackendDetail::PreparedSweeps sweeps;'
    start=s.index(mark,s.index('btScalar btSequentialImpulseConstraintSolver::solveGroupCacheFriendlyIterations('))
    end=s.index('\n\t}\n\treturn 0.f;',start)
    s=s[:start]+pre+'''
        auto extended=[&]() __attribute__((noinline)) -> btScalar {
'''+s[start:end]+'''
            return 0.f;
        };
        return extended();'''+s[end:]
    start=original.index('btScalar btSequentialImpulseConstraintSolver::solveGroup(')
    group=original[original.index('\n\tsolveGroupCacheFriendlySetup(',start):original.index('\n}',start)]
    s=isolation(s,'solveGroup','    btModeOne::Island groupScope(','''    if (!hookRun && !btModeOne::group) {
        const auto& infoGlobal=requested;
'''+group+'''
    }''')
    # A nested capture must still be masked even when this island owns none.
    point='    {\n        btModeOne::Capture capture{'
    s=once(s,point,'''    if (!trackNative && !btModeOne::current)
        constraint->getInfo2(&info2);
    else
'''+point)
    # Avoid the general writeback loop when no ordered session is in force.
    begin='void btSequentialImpulseConstraintSolver::writeBackBodies('
    block=original[original.index(begin):]
    block=block[block.index('\n{')+2:block.index('\n}')]
    x=s.index('\n{',s.index(begin))+2
    s=s[:x]+'''
    if (!btModeOne::group) {
'''+block+'''
        return;
    }
'''+s[x:]
    # SI in the absence of a phase plan needs no capture, controlled
    # contact classification or FP32 motion bridge. Keep the original
    # finalizeExtensionRow call (custom providers also use this entry).
    for method in ('convertJoint','convertBodies','convertContacts'):
        signature='void btSequentialImpulseConstraintSolver::'+method+'('
        def limits(unit):
            first=unit.index('\n{',unit.index(signature))+2
            return first,unit.index('\n}',first)
        a,b=limits(original)
        plain=original[a:b]
        a,b=limits(s)
        slow=s[a:b]
        active='btModeOne::group'
        if method=='convertJoint':
            assert 'finalizeExtensionRow(' in plain
            active+=' || btModeOne::current'
        if method=='convertBodies':
            # Float has no precision bridge.
            s=s[:a]+'\n#ifdef BT_USE_DOUBLE_PRECISION\n'+'''    if (!btModeOne::group) {
'''+plain+'''
        return;
    }
#endif
'''+slow+s[b:]
        else:
            s=s[:a]+'''
    if (!('''+active+''')) {
'''+plain+'''
        return;
    }
    auto configured=[&]() __attribute__((noinline)) {
'''+slow+'''
    };
    configured();'''+s[b:]
    return compact(s,original)

def world(text,original):
    s=provider(text)
    # Use the exact private body/row types and kernels without the optional
    # projection, visits or cache writes. No additional class members.
    helpers=region(original,'namespace\n{\n// DyTGSDynamics.cpp','// The articulation world uses')
    helpers=once(helpers,'namespace\n{','namespace { namespace btIdleKernel\n{')+'\n}\n'
    iterate=region(original,'    void iterate(int iteration,','    int iterationCount(')
    s=once(s,'    void iterate(int iteration,',iterate.replace('void iterate(','void iteratePlain(')+'    void iterate(int iteration,')
    entry='void btPhysXTgsDynamicsWorld::solveSingleStep(btScalar dt)'
    s=once(s,entry,helpers+entry)
    body=region(original[original.index(entry):],'    if(m_internalPreTickCallback)', '\n}\n\nvoid btPhysXTgsDynamicsWorld::performDiscreteCollisionDetection')
    names=('NativeBodyState BodyState PreparedRow findBody isDynamic prepareNativeVelocity '
           'projectedVelocity response apply massDot diagonalizeSlerp preprocessRows sortRows '
           'prepareRow solveNativeRow solveRow appendRigidRows rigidFeedback').split()
    body=re.sub(r'(?<![\w.:>])('+'|'.join(names)+r')\b',r'btIdleKernel::\1',body)
    body=body.replace('bullet.iterate(', 'bullet.iteratePlain(')
    # These arrays are local to the substep. Their contents and insertion order
    # are identical. Avoid growing the body and row buffers repeatedly.
    body=once(body,'btAlignedObjectArray<btIdleKernel::BodyState> bodies;',
        'btAlignedObjectArray<btIdleKernel::BodyState> bodies;\n    bodies.reserve(m_nonStaticRigidBodies.size());')
    body=once(body,'btAlignedObjectArray<btIdleKernel::PreparedRow> rows;', '''btAlignedObjectArray<btIdleKernel::PreparedRow> rows;
    int reserveRows=0;
    for(int i=0;i<inputs.size();++i){
        const int n=inputs[i].m_rows.size();
        if(n>INT_MAX-reserveRows){reserveRows=0;break;}
        reserveRows+=n;
    }
    if(reserveRows)rows.reserve(reserveRows);''')
    for line,extra in [('btAlignedObjectArray<btCollisionObject*> collisionBodies;', 'collisionBodies.reserve(getNumCollisionObjects());'),
                       ('btAlignedObjectArray<btTypedConstraint*> owners;', 'owners.reserve(m_constraints.size());'),
                       ('btAlignedObjectArray<btTypedConstraint*> bulletConstraints;', 'bulletConstraints.reserve(m_constraints.size()-owners.size());')]:
        body=once(body,line,line+'\n    '+extra)
    # Avoid a separate dispatch for rigid-only SI, which already exits via the
    # ordinary dynamics world. All hook, protected, explicit and nested calls
    # retain the complete original extended implementation.
    anchor='    if(m_internalPreTickCallback)(*m_internalPreTickCallback)(this,dt);\n    if(cross'
    branch='''    if (!btHook::current && !cross && !btModeOne::group && !btRowDetail::Scope::head() &&
        !d6s::active && !d6lr::current && !btTwo::protectedWorld &&
        !m_internalPreTickCallback && btIdle::ordinary(m_constraints)) {
        D6HC_MARK(0);
        auto plainStep=[&]() {
'''+body+'''
        };
        plainStep();
        return;
    }
    D6HC_MARK(1);
'''
    s=once(s,anchor,branch+anchor)
    # A one-to-one choice already at the same index is authoritative.
    # No cache survives a remove, swap, backend update or restore.
    for arg in ['m_constraints[i]', 'owner']:
        key='getConstraintBackend('+arg+')'
        replacement=('(i<m_backendChoices.size() && m_backendChoices[i].constraint=='+arg+
                     ' ? m_backendChoices[i].backend : '+key+')')
        assert s.count(key)==(4 if arg=='m_constraints[i]' else 2)
        s=s.replace(key,replacement)
    return '#include <climits>\n'+s
def compact(s,original):
    # One pass over verified nonempty joint runs. Reuse stock termination,
    # per-row budgets, response offsets, zero response and statistics.
    s=once(s,'#include "providers.hpp"','#include "providers.hpp"\n#include "plain_joints.hpp"')
    key='        if (!btHook::forSolver(this) && !btModeOne::group && !btRowDetail::Scope::head() &&\n            btIdle::ordinaryPool(m_tmpSolverNonContactConstraintPool)) {'
    a=s.index(key)
    loop=region(s[a+len(key):],'\t\tfor (int iteration = 0;', '            return 0.f;')
    call='m_leastSquaresResidual = solveSingleIteration(iteration, bodies, numBodies, manifoldPtr, numManifolds, constraints, numConstraints, infoGlobal, debugDrawer);'
    f='btScalar btSequentialImpulseConstraintSolver::resolveSingleConstraintRowGeneric('
    body=region(original[original.index(f):],'\n{','\n}')+'\n}'
    assert 'if (c.m_jacDiagABInv == 0) return 0;' in body
    body=once(body,'m_resolveSingleConstraintRowGeneric(', 'gResolveSingleConstraintRowGeneric_scalar_reference(')
    check='''        const bool idle=!btHook::forSolver(this) && !btModeOne::group && !btRowDetail::Scope::head();
        const bool compact=idle && PGS_LEVEL>=1 &&
            &typeid(*this)==&typeid(btSequentialImpulseConstraintSolver) &&
            m_resolveSingleConstraintRowGeneric==gResolveSingleConstraintRowGeneric_scalar_reference &&
            !(infoGlobal.m_solverMode & SOLVER_RANDMIZE_ORDER) &&
            !numManifolds && !m_tmpSolverContactConstraintPool.size() &&
            !m_tmpSolverContactFrictionConstraintPool.size() &&
            !m_tmpSolverContactRollingFrictionConstraintPool.size() &&
            btIdle::plainJoints(constraints,numConstraints,m_tmpConstraintSizesPool,
                                m_tmpSolverNonContactConstraintPool,m_orderNonContactConstraintPool);
        if(compact) PGS_HIT();
        if(compact && PGS_LEVEL>=2) {
            auto direct=[](btSolverBody& bodyA,btSolverBody& bodyB,const btSolverConstraint& c) -> btScalar '''+body+''';
'''
    kernel='''D6HC_MARK(2);
            btScalar worst=0;
            for(int j=0;j<m_tmpSolverNonContactConstraintPool.size();++j){
                auto& c=m_tmpSolverNonContactConstraintPool[j];
                if(iteration<c.m_overrideNumSolverIterations){
                    auto& left=m_tmpSolverBodyPool[c.m_solverBodyIdA];
                    auto& right=m_tmpSolverBodyPool[c.m_solverBodyIdB];
                    const btScalar r=PGS_LEVEL>=3?direct(left,right,c):resolveSingleConstraintRowGeneric(left,right,c);
                    worst=btMax(worst,r*r);
                }
            }
            m_leastSquaresResidual=worst;'''
    check+=once(loop,call,kernel)+'''
            return 0.f;
        }
        if (idle && (compact || btIdle::ordinaryPool(m_tmpSolverNonContactConstraintPool))) {'''
    return once(s,key,check)
