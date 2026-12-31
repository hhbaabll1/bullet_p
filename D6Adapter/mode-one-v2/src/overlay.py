"""Generate the opt-in mode-one policy in the isolated Step 11 build only."""
from pathlib import Path
import difflib,sys,hashlib,re,shutil
w=Path(sys.argv[1]).resolve()
p=Path(sys.argv[2])
root=w/'overlay/src/BulletDynamics'
o=w/'mapping/base/overlay'
inc=root/'ConstraintSolver'
src=Path(__file__).parent
up=p/'bullet_p/src/BulletDynamics/ConstraintSolver'
assert (w/'phase.patch').is_file() and not (w/'mode-one.patch').exists()
diff=[]
changes={}
def sub(s,k,v,n=1):
    if s.count(k)!=n:raise ValueError('anchor: '+k+' count='+str(s.count(k)))
    return s.replace(k,v)
def edit(f,fn,origin=None):
    if f not in changes:changes[f]=[(origin or f).read_text(),None]
    old=changes[f][1] or changes[f][0]
    new=fn(old)
    if old==new:raise ValueError(str(f))
    changes[f][1]=new
def emit(f,old,new):
    name=f.relative_to(w).as_posix()
    diff.extend(difflib.unified_diff(old.splitlines(True),new.splitlines(True),'a/'+name,'b/'+name))
    f.write_text(new)
def frozen(f,sha):
    b=f.read_bytes()
    if hashlib.sha256(b).hexdigest()!=sha:raise ValueError(str(f))
    return b.decode().replace('\r\n','\n')
def session(s):
    return sub(s,'    bool restart=false,','''    bool native=false,contacts=false;
    std::vector<btScalar> normalVelocity;
    bool restart=false,''')
edit(inc/'btBackendPreparation.h',session)

def host(s):
    s='''#include <d6m/host.h>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btFixedConstraint.h>
#include <typeinfo>
'''+s
    s=sub(s,'if(o.flags&~15u)return D6_INVALID;', '''if((o.flags&~63u) || ((o.flags&D6T_CONTACTS) && !(o.flags&D6T_NATIVE)))return D6_INVALID;''')
    s=sub(s,'plan.flags=o.flags;', '''plan.native=o.flags&D6T_NATIVE;plan.contacts=o.flags&D6T_CONTACTS;
        plan.flags=o.flags;''')
    s=sub(s,'plan.kinematic && !world.getSimulationIslandManager()', '(plan.kinematic || plan.native) && !world.getSimulationIslandManager()')
    s=sub(s,'if(p.kinematic)info.m_minimumSolverBatchSize=1;', 'if(p.kinematic || p.native)info.m_minimumSolverBatchSize=1;')
    s=sub(s,'''                if(!plan.owners.count(a) || world.getConstraintBackend(a)!=BT_CONSTRAINT_BACKEND_BULLET ||
                    a->getOverrideNumSolverIterations()>0 || a->getJointFeedback() ||
                    a->getBreakingImpulseThreshold()!=SIMD_INFINITY)return false;''','''                if(world.getConstraintBackend(a)!=BT_CONSTRAINT_BACKEND_BULLET)return false;
                if(plan.owners.count(a)){
                    if(a->getOverrideNumSolverIterations()>0 || a->getJointFeedback() ||
                       a->getBreakingImpulseThreshold()!=SIMD_INFINITY)return false;
                }else{
                    // Exact classes only. A derived class may synthesize arbitrary
                    // rows. Never guess its velocity RHS from its constraint enum.
                    const auto& t=typeid(*a);
                    if(!plan.native || (t!=typeid(btPoint2PointConstraint) &&
                       t!=typeid(btHingeConstraint) && t!=typeid(btSliderConstraint) &&
                       t!=typeid(btFixedConstraint) && t!=typeid(btGeneric6DofConstraint)))return false;
                    if(t==typeid(btPoint2PointConstraint) &&
                        static_cast<btPoint2PointConstraint*>(a)->m_useSolveConstraintObsolete)return false;
                }''')
    return s
edit(o/'v2/src/host.cpp',host)
edit(o/'v1/src/advanced.cpp',lambda s:sub(s,'    if(d.admission!=D6_REUSE_READY || !(c.options.flags&D6C_APPLY))return false;',
'''    if(auto* phase=btTwo::get(s.world))if(!phase->warm)return false;
    if(d.admission!=D6_REUSE_READY || !(c.options.flags&D6C_APPLY))return false;'''))
def world(s):
    s=sub(s,'getDispatcher()->getNumManifolds()!=0)\n                btHook::fail("strict SI requires its paired solver and a contact-free world");',
        '''(!paired->contacts && getDispatcher()->getNumManifolds()!=0))
                btHook::fail("strict SI requires its paired solver and contact policy");''')
    return sub(s,'if(!paired->preflight())btHook::fail("phase pairing or topology changed");',
    '''if(!paired->preflight() || (paired->native && getSolverInfo().m_minimumSolverBatchSize!=1))
                btHook::fail("phase pairing or topology changed");''')
edit(root/'Dynamics/btPhysXTgsDynamicsWorld.cpp',world)

# Mirror only the native motor, spring and restitution terms during the SAME
# getInfo2 invocation. Original stores (including ERP, CFM and bounds) run
# unmodified. Velocity targets are not obtained by subtracting large biases.
shutil.copyfile(src/'btModeOneTargets.h',inc/'btModeOneTargets.h')
def instrument(s):
    out=['#include "btModeOneTargets.h"\n']
    tag='info->m_constraintError[srow]'
    for line in s.splitlines(True):
        text=line.strip()
        if text.startswith(tag) and ('mot_fact' in line or ' *=' in line or 'vel + f / m' in line or 'SIMD_INFINITY' in line):
            if ' *=' in line:
                rhs=text.split('*=',1)[1].strip('; ')
                stmt='btModeOne::scale(info->m_constraintError,srow,'+rhs+');'
            else:
                stmt='btModeOne::store(info->m_constraintError,srow,'+tag+');'
            line=line[:len(line)-len(line.lstrip())]+'{ '+text+' '+stmt+' }\n'
        # Compare restitution to the unbiased drive, even where the position
        # bias was large enough to hide bounce during the first phase.
        if text.startswith('if (newc ') and tag in line:
            low='true' if 'newc >' in line else 'false'
            out.append('            btModeOne::bounce(info->m_constraintError,srow,newc,'+low+');\n')
        if text.startswith('if (bounceerror ') and tag in line:
            low='true' if 'bounceerror >' in line else 'false'
            out.append('            btModeOne::bounce(info->m_constraintError,srow,bounceerror,'+low+');\n')
        out.append(line)
    result=''.join(out)
    if 'btModeOne::store' not in result:raise ValueError('motor capture')
    return result
for cls,sha in {
    'Hinge':'5a2255ff92bb565441b978d97f9292911218340c55b3d0fa177b88070b9a1ac3',
    'Slider':'0f85292f11fc9507201666635877e1b7db340002686bac33a1c0818a6155ba72',
    'Generic6Dof':'f0e5d97eaf3ac1cd7dc57be66dc5b8bd4d983e17e495cb3455cf865b0ed977eb',
    'Generic6DofSpring2':'825ac8e7aa6c6d3221012ed03684b92afD78abe7eea66dafe053b1c624ded8cb'.lower()
}.items():
    name='bt'+cls+'Constraint.cpp'
    frozen(up/name,sha)
    edit(inc/name,instrument,up/name)

# Use the pinned original contact preparation and tangent retraction on the
# shared Bullet pools. Only ordinary isotropic sliding is enabled here.
original=frozen(p/'D6/bullet/PhysX D6/btPhysXTwoPhase.h','c8e923cd8884d8ad43fa4588e4007ea3365127ccf17e10d9670571c9ad05d638')
post=original.split('        m_contactVelocityRhs.resize(',1)[1].split('\n    }',1)[0]
post='        plan->normalVelocity.resize('+post.replace('m_contactVelocityRhs','plan->normalVelocity')
post=post.split('            if(!anisotropicRows.empty()',1)[0]+'            // Ordinary sliding'+post.split('            // Ordinary sliding',1)[1]
undo=original.split('btScalar result=Base::solveSingleIteration(',1)[1].split('\n',1)[1].split('        return result;',1)[0]
undo=undo.replace('if(m_contactGroup)','').replace('this->applySeedResponse','btHook::siApplyPair').replace('this->m_tmpSolverBodyPool[row.m_solverBodyIdA],\n                    this->m_tmpSolverBodyPool[row.m_solverBodyIdB],row,undo);','row,this->m_tmpSolverBodyPool[row.m_solverBodyIdA],\n                    this->m_tmpSolverBodyPool[row.m_solverBodyIdB],undo,scalar);')
assert undo.count('undo,scalar);')==2
def si(s):
    s=sub(s,'#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>', '''#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>
#include "btModeOneTargets.h"
namespace btModeOne {
thread_local Capture* current=nullptr;
// Scope the paired policy to a single solveGroup, not the whole world.
static thread_local btTwo::Session* group=nullptr;
struct Island {
    btTwo::Session* saved;
    Island(btTwo::Session* plan,btTypedConstraint** list,int count):saved(group){
        group=plan;
        if(plan && plan->native){
            group=nullptr;
            for(int i=0;i<count;++i)
                if(list[i]->isEnabled() && plan->owners.count(list[i])){group=plan;break;}
        }
        if(group)group->normalVelocity.clear();
    }
    ~Island(){group=saved;}
};
}''')
    s=sub(s,'    const auto* plan=hookRun?btTwo::get(hookRun->world):nullptr;', '''    btModeOne::Island groupScope(hookRun?btTwo::get(hookRun->world):nullptr,constraints,numConstraints);
    auto* plan=btModeOne::group;
    if(hookRun && !hookRun->mixed)hookRun->siPhase=BT_HOOK_SINGLE;''')
    s=sub(s,'        auto* plan=run?btTwo::get(run->world):nullptr;', '        auto* plan=btModeOne::group;')
    s=sub(s,'    if(plan){\n        strict=requested;', '''    if(plan){
        for(int i=0;i<numConstraints;++i)if(constraints[i]->isEnabled() &&
            constraints[i]->getOverrideNumSolverIterations()>0)btHook::fail("per-joint budget in paired island");
        strict=requested;''')
    s=sub(s,'constraint->getInfo2(&info2);', '''const bool trackNative=btModeOne::group && btModeOne::group->native &&
        !btModeOne::group->owners.count(constraint);
    {
        btModeOne::Capture capture{info2.m_constraintError,currentConstraintRow,info2.rowskip,info1.m_numConstraintRows};
        btModeOne::Guard scope(trackNative?&capture:nullptr);
        constraint->getInfo2(&info2);
    }''')
    s=sub(s,'btScalar velocityError = restitution - rel_vel * info2.m_damping;', '''btScalar velocityError = restitution - rel_vel * info2.m_damping;
            if(trackNative){
                const btScalar rhs=(solverConstraint.m_rhsPenetration - rel_vel*info2.m_damping) *
                    solverConstraint.m_jacDiagABInv;
                if(!std::isfinite(rhs))btHook::fail("invalid native velocity RHS");
                solverConstraint.m_rhsPenetration=rhs;
            }''')
    s=sub(s,'        if(run->mixed || plan->solver!=this || numManifolds ||','        if(!run || run->mixed || plan->solver!=this || (numManifolds && !plan->contacts) ||')
    s=sub(s,'                auto* p=ext?ext->prepared1D(r.m_frictionIndex):nullptr;', '''                if(!plan->owners.count(owner)){
                    if(!plan->native || ext || run->si.rows[i].seeded || run->si.rows[i].custom ||
                        !std::isfinite(r.m_rhs) || !std::isfinite(r.m_cfm) ||
                        !(r.m_lowerLimit<=0 && r.m_upperLimit>=0))
                        btHook::fail("incompatible native row");
                    active.push_back(nullptr);
                    continue;
                }
                auto* p=ext?ext->prepared1D(r.m_frictionIndex):nullptr;''')
    s=sub(s,'for(auto* p:active)if(p->program.failed)','for(auto* p:active)if(p && p->program.failed)')
    s=sub(s,'m_analyticsData.m_numContactManifolds=0;', 'm_analyticsData.m_numContactManifolds=numManifolds;')
    s=sub(s,'for(int i=0;i<pool.size();++i)pool[i].m_rhs=active[i]->velocityRhs;', '''for(int i=0;i<pool.size();++i){
                pool[i].m_rhs=active[i]?active[i]->velocityRhs:pool[i].m_rhsPenetration;
                pool[i].m_rhsPenetration=0;
            }
            if(plan->normalVelocity.size()!=size_t(m_tmpSolverContactConstraintPool.size()))
                btHook::fail("incomplete normal conversion");
            for(int i=0;i<m_tmpSolverContactConstraintPool.size();++i)
                m_tmpSolverContactConstraintPool[i].m_rhs=plan->normalVelocity[i];''')
    s=sub(s,'                        auto& h=plan->history.at(active[i]);','''                        if(!active[i])continue;
                        auto& h=plan->history.at(active[i]);''')
    s=sub(s,'                plan->history.at(active[i]).velocity=', '                if(active[i])plan->history.at(active[i]).velocity=')
    s=sub(s,'\t\tconvertContact(manifold, infoGlobal);\n\t}\n}', '''        auto* plan=btModeOne::group;
        if(!plan || !plan->contacts){convertContact(manifold,infoGlobal);continue;}
        const auto* a=manifold->getBody0();
        const auto* b=manifold->getBody1();
        if(a->hasAnisotropicFriction() || b->hasAnisotropicFriction() ||
            a->getCcdMotionThreshold()!=0 || b->getCcdMotionThreshold()!=0)
            btHook::fail("anisotropy or CCD requires the extended contact policy");
        btContactSolverInfo split=infoGlobal;
        split.m_splitImpulse=true;split.m_splitImpulsePenetrationThreshold=SIMD_INFINITY;
        convertContact(manifold,split);
    }
    auto* plan=btModeOne::group;
    if(plan && plan->contacts){
'''+post+'''
    }
}''')
    s=sub(s,'\tif (hookRun) hookRun->si.after();', '''    if(btModeOne::group && btModeOne::group->contacts){
        const bool scalar=getActiveConstraintRowSolverGeneric()==getScalarConstraintRowSolverGeneric();
'''+undo+'''
    }
    if (hookRun) hookRun->si.after();''')
    s=sub(s,'if (infoGlobal.m_solverMode & SOLVER_USE_WARMSTARTING)\n\t{\n\t\twriteBackContacts(','''if ((infoGlobal.m_solverMode & SOLVER_USE_WARMSTARTING) ||
        (btModeOne::group && btModeOne::group->contacts))
    {
        writeBackContacts(''')
    return s
edit(inc/'btSequentialImpulseConstraintSolver.cpp',si)
def policy(s):
    return sub(s,'if((o.flags&~63u)', 'if((o.flags&D6T_CONTACTS) && (o.flags&D6T_WARM))return D6_UNSUPPORTED;\n    if((o.flags&~63u)').replace('if(t==typeid(btPoint2PointConstraint) &&',
            '''if(t==typeid(btGeneric6DofConstraint) &&
                        static_cast<btGeneric6DofConstraint*>(a)->m_useSolveConstraintObsolete)return false;
                    if(t==typeid(btPoint2PointConstraint) &&''')
edit(o/'v2/src/host.cpp',policy)
def shared(s):
    s=sub(s,'(!paired->contacts && getDispatcher()->getNumManifolds()!=0)', '(!paired->native && getDispatcher()->getNumManifolds()!=0)')
    return sub(s,'                btHook::fail("phase pairing or topology changed");','                btHook::fail("phase pairing or topology changed");\n'+(src/'contact.inc').read_text())
edit(root/'Dynamics/btPhysXTgsDynamicsWorld.cpp',shared)
def finish(s):
    s=sub(s,'\t\t//do a callback here?', '''        else if(btModeOne::group && btModeOne::group->contacts)pt->m_appliedImpulseLateral2=0;
        //do a callback here?''')
    s=sub(s,'!(plan->warm && plan->allowScaled))btHook::fail', '''!(plan->warm && plan->allowScaled) &&
               !(plan->contacts && plan->restart && !plan->warm &&
                 m_tmpSolverContactConstraintPool.size()))btHook::fail''')
    s=sub(s,'(numManifolds && !plan->contacts)', '(m_tmpSolverContactConstraintPool.size() && !plan->contacts)')
    s=sub(s,'residual = btHook::siSolve(hookRun->si, poolIndex, constraint, m_tmpSolverBodyPool,','''if(btModeOne::group)btHook::fail("paired native row cannot replace its SI kernel");
                residual = btHook::siSolve(hookRun->si, poolIndex, constraint, m_tmpSolverBodyPool,''')
    # A value-only signature of enabled native owners and endpoint identities.
    # No extra work in the row loop, and no retained pointer dereference.
    s=sub(s,'thread_local Capture* current=nullptr;', '''thread_local Capture* current=nullptr;
static thread_local const btTwo::Peers* pending=nullptr;
struct Neighbours {
    const btTwo::Peers* prev;
    btTwo::Peers keys;
    Neighbours(btTypedConstraint** constraints,int count,btPersistentManifold** manifolds,int nm)
        :prev(pending){
        for(int j=0;j<count;++j){
            auto* c=constraints[j];
            if(!c->isEnabled() || dynamic_cast<btBackendPreparation*>(c))continue;
            keys.push_back(reinterpret_cast<uintptr_t>(c));
            keys.push_back(uintptr_t(c->getConstraintType()));
            keys.push_back(reinterpret_cast<uintptr_t>(&c->getRigidBodyA()));
            keys.push_back(reinterpret_cast<uintptr_t>(&c->getRigidBodyB()));
        }
        for(int j=0;j<nm;++j){
            auto* m=manifolds[j];
            if(!m->getNumContacts())continue;
            keys.push_back(0);
            keys.push_back(uintptr_t(m->getNumContacts()));
            keys.push_back(reinterpret_cast<uintptr_t>(m->getBody0()));
            keys.push_back(reinterpret_cast<uintptr_t>(m->getBody1()));
        }
        pending=&keys;
    }
    ~Neighbours(){pending=prev;}
};''')
    s=sub(s,'btHook::siBegin(*hookRun, m_tmpSolverBodyPool,', '''btModeOne::Neighbours scope(constraints,hookRun->mixed?0:numConstraints,
                manifoldPtr,hookRun->mixed?0:numManifolds);
            btHook::siBegin(*hookRun, m_tmpSolverBodyPool,''')
    return s+'''
const btTwo::Peers* btTwo::nativePeers(){return btModeOne::pending;}
'''
edit(inc/'btSequentialImpulseConstraintSolver.cpp',finish)
edit(inc/'btBackendPreparation.h',lambda s:sub(s,'namespace btTwo {','''#include <stdint.h>
namespace btTwo {
typedef std::vector<uintptr_t> Peers;
const Peers* nativePeers();'''))

edit(o/'v1/src/state.hpp',lambda s:'#include <vector>\n'+sub(s,'        D6COptionsV2 options{};', '        std::vector<uintptr_t> nativePeers;\n        D6COptionsV2 options{};'))
def cache(s):
    s=sub(s,'    const bool enabled=c.options.flags&D6C_CACHE;', '''    const auto* keys=(!tgs && !e.mixed)?btTwo::nativePeers():nullptr;
    bool peersChanged=false;
    if(keys){
        peersChanged=c.nativePeers!=*keys;
        if(peersChanged)c.nativePeers=*keys;
    }else c.nativePeers.clear();
    const bool enabled=c.options.flags&D6C_CACHE;''')
    return sub(s,'    else if(request && (((e.groupScaled', '''    else if(peersChanged)d.admission=D6_REUSE_TOPOLOGY_CHANGED;
    else if(request && (((e.groupScaled''')
edit(o/'v1/src/advanced.cpp',cache)
def example(s):
    s=sub(s,'    OK(sim.bind(world));','    OK(sim.enablePgsCache());\n    OK(sim.bind(world));')
    key='    }\n    OK(host.destroy(world,joint));'
    return '#include <d6m/host.h>\n'+sub(s,key,(src/'example.inc').read_text()+key)
edit(o/'prepared.cpp',example)
for f,(old,new) in changes.items():emit(f,old,new)
shutil.copyfile(inc/'btBackendPreparation.h',w/'runtime/include/BulletDynamics/ConstraintSolver/btBackendPreparation.h')
(w/'mode-one.patch').write_text(''.join(diff))
