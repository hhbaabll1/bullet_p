"""Step 5 patches only generated step 4 copies. Require one match per anchor."""
from pathlib import Path
import difflib,sys,shutil
w=Path(sys.argv[1]).resolve()
s=Path(__file__).resolve().parent
g=w/'precision'
o=w/'mapping/base/overlay'
v1=o/'v1/src'
v2=o/'v2/src'
(g/'include/d6e').mkdir()
shutil.copy(s/'host.h',g/'include/d6e')
for f in ['effective.hpp','effective.inc']:shutil.copy(s/f,g)
changes=[]
def edit(path,pairs):
    assert path.resolve().is_relative_to(w)
    a=x=path.read_text()
    for old,new in pairs:
        if x.count(old)!=1:raise RuntimeError((path,old,x.count(old)))
        x=x.replace(old,new)
    name=str(path.relative_to(w))
    changes.extend(difflib.unified_diff(a.splitlines(True),x.splitlines(True),'a/'+name,'b/'+name))
    path.write_text(x)
edit(v2/'core.cpp',[
    ('#include <d6n/host.h>','#include <d6n/host.h>\n#include <d6e/host.h>'),
    ('if(id==D6N_EXT_HOST)', 'if(id==D6E_EXT_HOST)return effectiveTable(n,out);\n        if(id==D6N_EXT_HOST)')])
edit(v2/'internal.hpp',[('D6Status numericTable(', 'D6Status effectiveTable(uint32_t,void*);\nD6Status numericTable(')])
edit(v1/'state.hpp',[('    int sweeps=-1;', '    bool response64=false;\n    int sweeps=-1;')])
edit(v2/'host.cpp',[
    ('#include "numeric.hpp"', '#include "effective.hpp"'),
    ('H* out,bool source,int sweeps=-1) {','H* out,bool source,int sweeps=-1,bool response64=false) {'),
    ('entry.sweeps=sweeps;','entry.sweeps=sweeps;\n        if(response64 && !s.policy())return D6_UNSUPPORTED;'),
    ('if(source)entry.joint.enableSourceMode();','Access::state(entry.joint).response64=response64;\n        if(source)entry.joint.enableSourceMode();'),
    ('#include "binding.inc"','#include "binding.inc"\n#include "effective.inc"'),
    ('D6Status numericTable(uint32_t n,void* out){','''D6Status effectiveTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6EHostV2))return D6_BUFFER_SIZE;
    const D6EHostV2 v{D6E_ABI_V2,n,sizeof(btScalar),sizeof(D6EInputV2),sizeof(D6EResultV2),
        sizeof(D6EInfoV2),effectiveCreate,effectiveInfo,effectiveEvaluate};
    std::memcpy(out,&v,n);return D6_OK;
}
D6Status numericTable(uint32_t n,void* out){'''),
    # Preserve every byte of the existing archive for COMPAT. The previously
    # unreachable range >INT_MAX+1 distinguishes explicitly native joints.
    ('    int sweeps=0;', '''    int sweeps=0;
    bool response64=false;
    uint32_t signature() const {
        return (uint32_t(sweeps)+1u) | (response64?UINT32_C(0xc0000000):0u);
    }'''),
    ('uint32_t budget=uint32_t(sweeps+1);','uint32_t budget=signature();'),
    ('m.source=s.sourceSetter;m.sweeps=s.sweeps;', 'm.source=s.sourceSetter;m.sweeps=s.sweeps;m.response64=s.response64;'),
    ('uint32_t sweeps=uint32_t(m.sweeps+1);','uint32_t sweeps=m.signature();'),
    ('if(sweeps!=uint32_t(m.sweeps+1))','if(sweeps!=m.signature())')])
# V1 still supplies the source transform, zero-row decision and admissible
# mass domain. For the opted-in PGS path the live row performs the final
# coefficient validation, including any scheduled forces and torques.
edit(v1/'advanced.cpp',[
    ('if (simulation && (small || (next.active.rows[i].flags&D6_SPRING))) {',
     '''const bool liveDouble=response64 && route==Backend::PGS && (sweeps>=0 || small);
        if (simulation && !liveDouble && (small || (next.active.rows[i].flags&D6_SPRING))) {''')])
world=v1/'world.cpp'
old=world.read_text()
def block(start,end):
    i=old.index(start)
    return old[i:old.index(end,i)]
guards=block('        const float r=detail::narrow(response);','        // SI folds the start velocity')
compat=block('        D6CoefficientsV1 c{};','        if (!std::isfinite(lower)')
tiny=block('        D6CoefficientsV1 c;\n        const float r=detail::narrow(response);','            row.m_lowerLimit=row.m_upperLimit=row.m_rhs=row.m_jacDiagABInv=0;')
def indent(value):
    return ''.join(('    ' if line.strip() else '')+line for line in value.splitlines(True))
use='''        D6EResultV2 live{};
        btScalar lower,upper;
        if(s.response64){
            const auto& policy=s.config.desc;
            if(!d6e::coefficients(v,scale,metric,dt,speed,plan.limits_are_forces,
                policy.allow_small_spring,policy.allow_small_scaled_response,live))return reject();
            lower=btScalar(live.lower);upper=btScalar(live.upper);
        }else{
'''+indent(compat.replace('const btScalar lower=','lower=').replace('const btScalar upper=','upper='))+'''            live.position_rhs=c.constant;live.velocity_rhs=c.unbiased;
            live.inverse_diagonal=c.inverse_diagonal;live.cfm=c.cfm;
        }
'''
# Reuse the same unscaled world tensor products for the diagonal and G.
guard='''        float r=0;
        d6e::Metric metric;
        if(s.response64){
            if(!d6n::environment())return reject();
            const auto endpoint=[&](const btRigidBody& body,const btVector3& l,const btVector3& j,
                                    const btVector3& iJ,double linearScale,double angularScale){
                if(!body.isStaticOrKinematicObject())
                    metric.add(l.length2()*body.getInvMass(),j.dot(iJ),linearScale,angularScale);
            };
            endpoint(ra,la,aa,inertiaA,scale.linear0,scale.angular0);
            endpoint(rb,lb,ab,inertiaB,scale.linear1,scale.angular1);
            response=btScalar(metric.response);
            if(!(response>getPhysXTgsSettings().m_minResponseThreshold))return reject();
        }else{
'''+indent(guards.replace("const float r=","r="))+'''        }

'''
# Ordinary SI uses its own regular coefficients. Retain its existing tiny
# exception and feed that exception through the same double implementation.
small='''        D6EResultV2 live{};
        bool valid=false;
        if(s.response64){
            const auto& ma=p.active.mass_scale;
            const auto& policy=s.config.desc;
            d6e::Metric m;
            const auto add=[&](const btRigidBody& rb,const btVector3& l,const btVector3& j,
                               double linearScale,double angularScale){
                if(!rb.isStaticOrKinematicObject())
                    m.add(l.length2()*rb.getInvMass(),j.dot(rb.getInvInertiaTensorWorld()*j),linearScale,angularScale);
            };
            add(getRigidBodyA(),row.m_contactNormal1,row.m_relpos1CrossNormal,ma.linear0,ma.angular0);
            add(getRigidBodyB(),row.m_contactNormal2,row.m_relpos2CrossNormal,ma.linear1,ma.angular1);
            m.response=response; // Actual SI response including the represented scale offset.
            valid=response>getPhysXTgsSettings().m_minResponseThreshold &&
                d6e::coefficients(v,ma,m,info.m_timeStep,speed,p.limits_are_forces,policy.allow_small_spring,
                                  policy.allow_small_scaled_response,live);
        }else{
            D6CoefficientsV1 c{};
            const float r=detail::narrow(response);
            valid=r>getPhysXTgsSettings().m_minResponseThreshold && std::isnormal(r) &&
                std::isfinite(1.f/r) && s.session.policy()->coefficients(&v,detail::narrow(info.m_timeStep),
                    r,detail::narrow(speed),s.config.desc.allow_small_spring,&c)==D6_OK;
            live.position_rhs=c.constant;live.inverse_diagonal=c.inverse_diagonal;live.cfm=c.cfm;
        }
        if(!valid){
'''
def use_live(text):
    return text.replace('c.constant','btScalar(live.position_rhs)').replace('c.inverse_diagonal','btScalar(live.inverse_diagonal)').replace('c.cfm','btScalar(live.cfm)').replace('c.unbiased','btScalar(live.velocity_rhs)')
prepared=block('        row.m_rhs=c.constant;','        out.positionCount=')
regular=block('        row.m_rhs=c.constant;\n        row.m_jacDiagABInv=c.inverse_diagonal;\n        row.m_cfm=c.cfm;\n        return true;', '    // Stage feedback')
edit(world,[
 ('#include "state.hpp"','#include "state.hpp"\n#include "effective.hpp"'),
 ('row.m_angularComponentA=(ra.getInvInertiaTensorWorld()*aa)*ra.getAngularFactor()*scale.angular0;', '''const btVector3 inertiaA=ra.getInvInertiaTensorWorld()*aa;
        const btVector3 inertiaB=rb.getInvInertiaTensorWorld()*ab;
        row.m_angularComponentA=inertiaA*ra.getAngularFactor()*scale.angular0;'''),
 ('row.m_angularComponentB=(rb.getInvInertiaTensorWorld()*ab)*rb.getAngularFactor()*scale.angular1;', '''row.m_angularComponentB=inertiaB*rb.getAngularFactor()*scale.angular1;
        if(s.response64){
            if(ra.isStaticOrKinematicObject())row.m_angularComponentA.setZero();
            if(rb.isStaticOrKinematicObject())row.m_angularComponentB.setZero();
        }'''),
 ('r+=(ra.getInvInertiaTensorWorld()*aa).dot(aa);','r+=inertiaA.dot(aa);'),
 ('r+=(rb.getInvInertiaTensorWorld()*ab).dot(ab);','r+=inertiaB.dot(ab);'),
 ('const btScalar response=scaled ?', 'btScalar response=s.response64 ? btScalar(0) : scaled ?'),
 (guards,guard),(compat,use),(prepared,use_live(prepared)),(tiny,small),(regular,use_live(regular))])
(w/'effective.patch').write_text(''.join(changes))
