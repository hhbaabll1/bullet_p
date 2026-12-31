"""Extend the pinned Step 15 build copies. Keep original repositories read-only."""
from pathlib import Path
import difflib,sys,shutil
w=Path(sys.argv[1]).resolve()
root=w/'overlay/src/BulletDynamics'
inc=root/'ConstraintSolver'
o=w/'mapping/base/overlay'
src=Path(__file__).parent
assert (w/'contact.patch').is_file() and not (w/'life.patch').exists()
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

# Keep existing ABI tables, constraint objects and v1 checkpoint format.
# Grant the in-process transaction access only on these build copies.
for name in ('joint','world'):
    edit(o/('v1/include/d6adapter/'+name+'.hpp'),lambda s:insert(s,'    friend class Checkpoint;', '    friend struct LifecycleAccess;\n'))
edit(o/'v1/src/wire.hpp',lambda s:insert(s,'    Wire()=default;',
    '    const std::vector<unsigned char>& encoded() const {return bytes_;}\n'))
edit(inc/'btBackendPreparation.h',lambda s:insert(s,'unsigned contactVersion();','extern thread_local const btPhysXTgsDynamicsWorld* protectedWorld;\nunsigned lifecycleVersion();\n'))
shutil.copyfile(inc/'btBackendPreparation.h',w/'runtime/include/BulletDynamics/ConstraintSolver/btBackendPreparation.h')
def world(s):
    s=insert(s,'unsigned btTwo::contactVersion()',
       'thread_local const btPhysXTgsDynamicsWorld* btTwo::protectedWorld=nullptr;\nunsigned btTwo::lifecycleVersion(){return 0x00020000u;}\n')
    s=insert(s,'    m_lifecycle.beginSimulation();',"""    // Per-attempt host bookkeeping. The external snapshot owns the bodies.
    const bool guarded=btTwo::protectedWorld==this;
    btAlignedObjectArray<btPhysXConstraintBreak> oldEvents;
    btAlignedObjectArray<btTypedConstraint*> oldSuspended;
    int oldSubstep=0,oldFirstBreak=0;
    if(guarded){
        oldEvents.copyFromArray(m_lifecycle.m_events);
        oldSuspended.copyFromArray(m_lifecycle.m_suspendedCollisionRefs);
        oldFirstBreak=m_lifecycle.m_firstBreak;
        oldSubstep=m_lifecycle.m_substep;
    }
""")
    return insert(s,'    return m_tgsStatus.isOk()?result:-1;',"""    if(guarded && (!m_tgsStatus.isOk() || result!=1)){
        m_lifecycle.m_events.copyFromArray(oldEvents);
        m_lifecycle.m_suspendedCollisionRefs.copyFromArray(oldSuspended);
        m_lifecycle.m_firstBreak=oldFirstBreak;
        m_lifecycle.m_substep=oldSubstep;
        m_contactRouting.resetSceneReports();
    }
""")
edit(root/'Dynamics/btPhysXTgsDynamicsWorld.cpp',world)
def actors(s):
    s=insert(s,'    uint64_t id=0;','    bool motionDriven=false;\n')
    s=sub(s,'static bool supported(World& world,btRigidBody& b) {',"""bool supported(World& world,btRigidBody& b) const {
        if(b.isKinematicObject()){
            btTransform pending;
            if(!motionDriven || !b.getMotionState() || b.getPhysXKinematicTarget(pending) ||
               b.getPhysXRuntime().enabled() || b.getInvMass()!=0)return false;
        }""")
    s=sub(s,'if (b.isStaticObject()) return !b.getPhysXRuntime().enabled();',
          'if (b.isStaticOrKinematicObject()) return !b.getPhysXRuntime().enabled();')
    return sub(s,'!b.getBroadphaseHandle() || b.isKinematicObject() || b.isPhysXSimulationDisabled()', 
                 '!b.getBroadphaseHandle() || b.isPhysXSimulationDisabled()')
edit(o/'v1/src/actor_state.hpp',actors)
edit(o/'v2/src/core.cpp',lambda s:'#ifdef D6X_WITH_HOST\n#include <d6l/host.h>\n#endif\n'+insert(s,
    '        if(id==D6C_EXT_HOST){','        if(id==D6L_EXT_HOST)return d6l_query(D6L_ABI_V2,n,static_cast<D6LHostV2*>(out));\n'))
def host(s):
    s=insert(s,'    bool stored=false;\n    World& world;', '    D6LStatsV2 life{};\n')
    s=insert(s,'D6Status createImpl(',part('transactions')+'\n')
    s=insert(s,'        switch(op) {',"""        if(op==D6X_ENABLE && e.joint.coordinate() && e.joint.coordinate()->isPhysXBroken())return D6_BUSY;
""")
    for name in ['c.world','world']:
        s=sub(s,between(s,'            if('+name+'.stepSimulation(dt,1,dt)!=1','\n            }')+'\n            }',
            '            if(auto rc=protectedStep(c,[&]{return runOne(c,dt);}))return rc;')
    s=sub(s,between(s,'            if(btStepWithSolverHooks(c.world,watch,dt,1,dt)!=1)','            if(auto rc=watch.finish())return rc;')+
        '            if(auto rc=watch.finish())return rc;',"""            if(auto rc=protectedStep(c,[&]() -> D6Status {
                if(btStepWithSolverHooks(c.world,watch,dt,1,dt)!=1)return failure(c);
                return watch.finish();
            }))return rc;""")
    s=insert(s,'    d6::World::removeConstraint(p);',"""    // An application can keep the detached Gear/Rack object alive longer
    // than the D6 coordinates it borrowed. Disconnect before it leaves the
    // list that protects those coordinates from premature destruction.
    if(handle_ && p && !getConstraintLifecycle().busy()){
        bool present=false;
        for(int i=0;i<getNumConstraints();++i)if(getConstraint(i)==p){present=true;break;}
        if(auto* link=present?dynamic_cast<btPhysXCouplingConstraint*>(p):nullptr){
            auto* c=directory().find(handle_);
            if(c && !c->inside){
                bool own=false;
                for(auto& kv:c->joints){
                    auto* q=kv.second.joint.coordinate();
                    if(q && (link->getReference(0)==q || link->getReference(1)==q)){
                        own=true;break;
                    }
                }
                if(own && couple(handle_,*link,0,0)!=D6_OK)return;
            }
        }
    }
""")
    s=insert(s,'D6Status World::bind(H& out)',part('interface')+'\n')
    return part('access')+'\n'+s
edit(o/'v2/src/host.cpp',host)
def example(s):
    s='#include <d6l/host.h>\n'+s
    k='    OK(k.create(session,world,&d,sizeof d,0,&joint));'
    s=sub(s,k,k+"""
    D6LHostV2 life{};
    OK(api.extension(session,D6L_EXT_HOST,D6L_ABI_V2,sizeof life,&life));
    OK(life.capacity(world,joint,8));
    OK(life.protect(world,1));""")
    return insert(s,'    OK(host.destroy(world,joint));',"""    D6LSampleV2 records[8]{};uint32_t saved=0;
    OK(life.history(world,joint,records,sizeof records[0],8,&saved));
    D6LStatsV2 totals{};OK(life.stats(world,&totals,sizeof totals));
    REQUIRE(saved && totals.committed && !totals.failed);
    std::printf("D6L samples=%u completed=%llu\\n",saved,(unsigned long long)totals.committed);
""")
edit(o/'prepared.cpp',example)
(w/'life.patch').write_text(''.join(diff))
