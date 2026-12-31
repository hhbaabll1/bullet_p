"""Extend the pinned Step 14 build copies. Keep original repositories read-only."""
from pathlib import Path
import difflib,sys,shutil
w=Path(sys.argv[1]).resolve()
root=w/'overlay/src/BulletDynamics'
inc=root/'ConstraintSolver'
o=w/'mapping/base/overlay'
src=Path(__file__).parent
assert (w/'tgs.patch').is_file() and not (w/'contact.patch').exists()
diff=[]
def sub(s,k,v,n=1):
    if s.count(k)!=n:raise ValueError('anchor: '+k+' count='+str(s.count(k)))
    return s.replace(k,v)
def edit(f,fn):
    old=f.read_text()
    new=fn(old)
    if old==new:raise ValueError(str(f))
    name=f.relative_to(w).as_posix()
    diff.extend(difflib.unified_diff(old.splitlines(True),new.splitlines(True),'a/'+name,'b/'+name))
    f.write_text(new)
def insert(s,k,text):return sub(s,k,text+k)
def between(s,a,b):
    i=s.index(a)
    return s[i:s.index(b,i)]
def part(name):return (src/(name+'.inc')).read_text()

import hashlib
def original(ext,sha):
    data=(Path(sys.argv[2])/('btPhysXTwoPhase.'+ext)).read_bytes()
    if hashlib.sha256(data).hexdigest()!=sha:raise ValueError('source skew '+ext)
    return data.decode()
cpp=original('cpp','5691751befcd06d901c4f3f19a5e09b8352b63dd8b9bb6656d90ecd84343e0c8')
h=original('h','c8e923cd8884d8ad43fa4588e4007ea3365127ccf17e10d9670571c9ad05d638')
def api(s):
    s=insert(s,'unsigned tgsHistoryVersion();','unsigned contactVersion();\n')
    return insert(s,'    bool native=false,contacts=false;',"""    bool kinematicContacts=false,torsion=false,contactMotion=false,anisotropic=false,anisotropicRolling=false;
    std::unordered_set<const void*> contactPairs;
    std::vector<unsigned char> controlled;
""")
edit(inc/'btBackendPreparation.h',api)
shutil.copyfile(inc/'btBackendPreparation.h',w/'runtime/include/BulletDynamics/ConstraintSolver/btBackendPreparation.h')
def host(s):
    s=sub(s,'if(btTwo::version()!=D6T_ABI_V2)','if(btTwo::version()!=D6T_ABI_V2 || btTwo::contactVersion()!=D6F_CONTACT_V2)')
    s=sub(s,'if(cross && (!(o.flags&D6T_NATIVE) || (o.flags&D6T_CONTACTS) ||','if(cross && (!(o.flags&D6T_NATIVE) ||')
    s=sub(s,'o.flags&~127u','o.flags&~4095u')
    s=insert(s,'    if((o.flags&D6T_CONTACTS) && (o.flags&D6T_WARM))',"""    if((o.flags&0xf80u) && (!(o.flags&D6T_CONTACTS) || !(o.flags&D6T_RESTART)))return D6_UNSUPPORTED;
    if(cross && (o.flags&D6T_CONTACTS) && !(o.flags&D6T_RESTART))return D6_UNSUPPORTED;
    if((o.flags&D6T_ANISOTROPIC_ROLLING) && !(o.flags&D6T_TORSION))return D6_UNSUPPORTED;
""")
    s=insert(s,'        plan.native=o.flags&D6T_NATIVE;',"""        plan.kinematicContacts=o.flags&D6T_KINEMATIC_CONTACTS;
        plan.contactMotion=o.flags&D6T_CONTACT_MOTION;
        plan.torsion=o.flags&D6T_TORSION;
        plan.anisotropic=o.flags&D6T_ANISOTROPIC;
        plan.anisotropicRolling=o.flags&D6T_ANISOTROPIC_ROLLING;
""")
    return '#include <d6f/host.h>\n'+s+'\nextern "C" uint32_t d6f_contact_version(void){return btTwo::contactVersion();}\n'
edit(o/'v2/src/host.cpp',host)

# The original registry, island scheduler and joint RTTI cannot be used
# across solver builds. Validate the actual rigid pair in the host island.
rolling=between(cpp,'class NativeRollingAnisotropy','// Capture the native callback')
check=between(cpp[cpp.index('void TwoPhaseContext::validateContactGroup'):],
    '    if(!std::isfinite(double(info.m_timeStep))','\n}\nvoid TwoPhaseContext::capture')
check=sub(check,between(check,'    for(int i=0;i<nj;++i)if(joints[i]->isEnabled())','    auto finiteVector='),'')
check=sub(check,'    for(int i=0;i<nb;++i)validateBody(bodies[i]);','')
check=sub(check,'[this,&finiteVector]','[&]')
helpers='namespace {\n'+rolling+"""
void validateContact(const btTwo::Session& plan,btPersistentManifold* m0,const btContactSolverInfo& info){
    const bool allowAnisotropicPgsFriction=plan.anisotropic,
        allowAnisotropicPgsRollingFriction=plan.anisotropicRolling,
        allowTorsionalPgsFriction=plan.torsion,allowKinematicPgsContacts=plan.kinematicContacts,
        allowPgsContactMotion=plan.contactMotion;
    const int nm=1;
    auto** manifolds=&m0;
"""+check+'\n}\n'+part('prepare')+'\n}\n'

def si(s):
    for name in ['','Friction','RollingFriction']:
        k='btSolverConstraint& solverConstraint = m_tmpSolverContact'+name+'ConstraintPool.expandNonInitializing();'
        s=sub(s,k,k+'\n\t'+'  '*(name=='')+'solverConstraint.m_linearResponseOffsetA=solverConstraint.m_linearResponseOffsetB=0;')
    body=s[s.index('void btSequentialImpulseConstraintSolver::convertContacts('):]
    s=sub(s,between(body,'\tint i;\n\tbtPersistentManifold* manifold = 0;','    if(plan && plan->contacts){\n        plan->normalVelocity.resize'),"""    auto* plan=btModeOne::group;
    const auto& info=infoGlobal;
    std::vector<unsigned char> anisotropicRows;
    if(plan)plan->controlled.clear();
    for(int i=0;i<numManifolds;++i){
        auto* manifold=manifoldPtr[i];
        const bool owned=plan && plan->contacts && plan->contactPairs.count(manifold);
        bool anisotropic=false;
        if(!owned)convertContact(manifold,infoGlobal);
        else{
            anisotropic=manifold->getBody0()->hasAnisotropicFriction() ||
                manifold->getBody1()->hasAnisotropicFriction();
            if(anisotropic)for(int j=0;j<manifold->getNumContacts();++j)
                manifold->getContactPoint(j).m_contactPointFlags&=~BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED;
            btContactSolverInfo split=infoGlobal;
            split.m_splitImpulse=true;split.m_splitImpulsePenetrationThreshold=SIMD_INFINITY;
            convertContact(manifold,split);
        }
        if(plan && plan->contacts){
            plan->controlled.resize(m_tmpSolverContactConstraintPool.size(),owned);
            anisotropicRows.resize(m_tmpSolverContactFrictionConstraintPool.size(),anisotropic);
        }
    }
""")
    s=insert(s,'            // Finite inputs can still overflow native contact setup.','            if(!plan->controlled[i])continue;\n')
    for name in ['Friction','RollingFriction']:
        k='            auto& row=this->m_tmpSolverContact'+name+'ConstraintPool[i];\n'
        j=s.index(k,s.index('plan->normalVelocity.resize'))+len(k)
        s=s[:j]+'            if(!plan->controlled[row.m_frictionIndex])continue;\n'+s[j:]
    s=insert(s,'            // Ordinary sliding rows also need',between(h,'            if(!anisotropicRows.empty()&&anisotropicRows[i]){','            // Ordinary sliding rows also need'))
    k='            const auto& normal=this->m_tmpSolverContactConstraintPool[row.m_frictionIndex];'
    j=s.index('    if(btModeOne::group && btModeOne::group->contacts){')
    s=s[:j]+sub(s[j:],k,'            if(!btModeOne::group->controlled[row.m_frictionIndex])continue;\n'+k,2)
    s=sub(s,'                m_tmpSolverContactConstraintPool[i].m_rhs=plan->normalVelocity[i];',
        '                if(plan->controlled[i])m_tmpSolverContactConstraintPool[i].m_rhs=plan->normalVelocity[i];')
    s=insert(s,'\t\tconst btSolverConstraint& solveManifold = m_tmpSolverContactConstraintPool[j];',"""        // In 3A the SI pool spans every component. An unrelated pair must
        // keep Bullet's own writeback policy even on a shared static floor.
        if(!(infoGlobal.m_solverMode & SOLVER_USE_WARMSTARTING) && btModeOne::group &&
           btModeOne::group->contacts && !btModeOne::group->controlled[j])continue;
""")
    return sub(s,'!plan->warm &&\n                 m_tmpSolverContactConstraintPool.size()', '!plan->warm')
edit(inc/'btSequentialImpulseConstraintSolver.cpp',si)

def world(s):
    s='#include <stdexcept>\n'+s
    s=insert(s,'namespace btBackendDetail {','unsigned btTwo::contactVersion(){return 0x00020000u;}\n')
    s=insert(s,'class btPhysXTgsBulletSolver : public',helpers)
    s=sub(s,between(s,'            // Active native islands unrelated to an external joint','            const auto& settings=getSolverInfo();'),
        '            if(paired->native)checkContactGroups(*this,*paired,getSolverInfo());\n')
    k=s.index('interleaved contact retraction not qualified')
    s=s[:s.rindex('        for(int i=0;i<getDispatcher()',0,k)]+"""        btContactSolverInfo pairInfo=getSolverInfo();
        pairInfo.m_timeStep=dt;
        checkContactGroups(*this,*cross,pairInfo);
"""+s[s.index('        if(cross->restart){',k):]
    s=sub(s,between(s,'        if(cross && (m_bulletContactRowCount ||','btHook::fail("unsupported interleaved response policy")'),
        """        if(cross && siRun->scaled && (cross->restart || cross->warm) &&
           !(cross->warm && cross->allowScaled) && !(cross->contacts && cross->restart && !cross->warm))""")
    s=insert(s,'    btModeOne::Rows& jointPool(){',"""    btModeOne::Rows& normals(){return m_tmpSolverContactConstraintPool;}
    btModeOne::Rows& sliding(){return m_tmpSolverContactFrictionConstraintPool;}
    btModeOne::Rows& rolling(){return m_tmpSolverContactRollingFrictionConstraintPool;}
""")
    s=sub(s,'        // Rebuild only D6 endpoints.', '        // Rebuild D6 and controlled contact endpoints.')
    s=insert(s,'        for(int i=0;i<joints.size();++i)if(slots[i]){',"""        if(plan.contacts){
            auto& normals=bullet.normals();
            if(plan.controlled.size()!=size_t(normals.size()) || plan.normalVelocity.size()!=plan.controlled.size())
                btHook::fail("interleaved contact layout changed");
            for(int i=0;i<normals.size();++i)if(plan.controlled[i]){
                auto& row=normals[i];
                touched[row.m_solverBodyIdA]=touched[row.m_solverBodyIdB]=1;
                row.m_rhs=plan.normalVelocity[i];
                row.m_appliedImpulse=0;
            }
            for(auto* rows:{&bullet.sliding(),&bullet.rolling()})
                for(int i=0;i<rows->size();++i){
                    auto& row=(*rows)[i];
                    if(plan.controlled[row.m_frictionIndex])row.m_appliedImpulse=0;
                }
        }
""")
    return insert(s,'            tgsLayout=std::move(layout);',"""            // Follow actual prepared contact blocks. A request with no rows
            // must not change the D6 cache topology on its own.
            members.push_back(uintptr_t(bullet.sliding().size()));
            members.push_back(uintptr_t(bullet.rolling().size()));
            members.push_back(uintptr_t(m_contactRouting.getPreparedNormalRowCount()));
            members.push_back(uintptr_t(m_contactRouting.getPreparedFrictionRowCount()));
            members.push_back(uintptr_t(m_contactRouting.getPreparedTorsionalRowCount()));
            for(int i=0;i<m_contactRouting.m_blocks.size();++i){
                auto& block=m_contactRouting.m_blocks[i];
                if(!block.m_manifold || !block.m_solver.getImpulses().size())continue;
                for(int j=0;j<2;++j)members.push_back(reinterpret_cast<uintptr_t>(block.m_objects[j]));
                members.push_back(uintptr_t(block.m_solver.getImpulses().size()));
                members.push_back(uintptr_t(block.m_solver.getFrictionImpulses().size()));
                members.push_back(uintptr_t(block.m_solver.getTorsionalImpulses().size()));
            }
""")
edit(root/'Dynamics/btPhysXTgsDynamicsWorld.cpp',world)
edit(o/'prepared.cpp',lambda s:'#include <d6f/host.h>\n'+insert(s,'        sim.removeConstraint(&fixed);\n        sim.removeRigidBody(&target);',part('example')))
(w/'contact.patch').write_text(''.join(diff))
