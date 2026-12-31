"""Step 20. Only D6Adapter scratch copies. No host kernel changes."""
from pathlib import Path
import difflib, sys
w=Path(sys.argv[1]).resolve()
o=w/'mapping/base/overlay'
if not (w/'tree.patch').is_file() or (w/'speed.patch').exists():raise ValueError('not a new tree')
patch=[]
def edit(rel,*subs):
    f=o/rel
    old=s=f.read_text()
    for k,v,*n in subs:
        if s.count(k)!=(n or [1])[0]:raise ValueError((rel,k,s.count(k)))
        s=s.replace(k,v)
    f.write_text(s)
    patch.extend(difflib.unified_diff(old.splitlines(True),s.splitlines(True),'a/'+rel,'b/'+rel))
edit('v1/src/state.hpp',('phase.reset();','retirePhase();',2),
     ('std::unique_ptr<D6TTraceV2> phase;', '''std::unique_ptr<D6TTraceV2> phase;
    // An inactive trace is never visible to readers. Broken traces stay live
    // until the normal lifecycle invalidates them.
    std::unique_ptr<D6TTraceV2> spareTrace;
    void retirePhase(){if(phase)spareTrace=std::move(phase);}
    void openPhase(){
        if(!phase)phase=std::move(spareTrace);
        if(phase)*phase=D6TTraceV2{};
        else phase.reset(new D6TTraceV2{});
    }'''))
edit('v1/src/world.cpp',('phase.reset();','retirePhase();'),
     ('s.phase.reset(new D6TTraceV2{});','s.openPhase();'),
     ('const auto& cb=m_prepared.m_anchorB;', '''const auto& cb=m_prepared.m_anchorB;
        const btVector3 armA=cb-vec(s.latest.body[0].p),armB=cb-vec(s.latest.body[1].p);
        const btVector3 correctionA=m_prepared.m_anchorA-cb;'''),
     ('v.arm[0]=cb-vec(s.latest.body[0].p);','v.arm[0]=armA;'),
     ('v.arm[1]=cb-vec(s.latest.body[1].p);','v.arm[1]=armB;'),
     ('v.correction[0]=m_prepared.m_anchorA-cb;','v.correction[0]=correctionA;'))
edit('v2/src/host.cpp',('s.phase.reset();','s.retirePhase();'),
     ('btTwo::Session plan;', '''btTwo::Session plan;
        if(c.joints.size()>1){
            plan.owners.reserve(c.joints.size());
            plan.stage.reserve(c.joints.size());
            plan.motion.reserve(c.joints.size());
            plan.history.reserve(2*c.joints.size());
        }'''),
     ('if(world.getConstraintBackend(a)==BT_CONSTRAINT_BACKEND_PHYSX_TGS){',
      '''const auto route=world.getConstraintBackend(a);
                if(route==BT_CONSTRAINT_BACKEND_PHYSX_TGS){'''),
     ('else if(world.getConstraintBackend(a)!=BT_CONSTRAINT_BACKEND_BULLET)','else if(route!=BT_CONSTRAINT_BACKEND_BULLET)'))
edit('v2/src/core.cpp',('D6BatchV1 b{};\n        if(auto rc=s.prepare(*x,b,cap))return rc;',
'''D6BatchV1 b;
        // Same checked provider as Session::prepare, one private staging buffer.
        if(auto rc=d6::ProviderAccess::write(s,*x,b,cap))return rc;'''))
(w/'speed.patch').write_text(''.join(patch))
