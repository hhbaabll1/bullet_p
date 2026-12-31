"""Generate a continuous-state extension only inside an isolated build tree."""
from pathlib import Path
import sys,hashlib,shutil,difflib
w=Path(sys.argv[1]).resolve()
src=Path(__file__).resolve().parent

g=w/'precision'
v=w/'mapping/base/overlay'
q=w/'overlay/src/BulletDynamics/ConstraintSolver'
(g/'include/d6v').mkdir()
shutil.copy(src/'host.h',g/'include/d6v')
delta=[]
def edit(path,items):
    p=path if isinstance(path,Path) else v/path
    assert p.resolve().is_relative_to(w)
    old=x=p.read_text()
    for key,repl in items:
        if isinstance(key,tuple):key=x[x.index(key[0]):x.index(key[1],x.index(key[0]))]
        if x.count(key)!=1:raise ValueError((p,key,x.count(key)))
        x=x.replace(key,repl)
    label=str(p.relative_to(w))
    delta.extend(difflib.unified_diff(old.splitlines(True),x.splitlines(True),'a/'+label,'b/'+label))
    p.write_text(x)


orig=Path(sys.argv[2]).resolve()/'bullet3-master/src'
for key,digest in [('LinearMath/btTransformUtil.h','add9774d16afa59c5cf0529df82133712cad28411e952b9c4cc00ffa8bfa37ee'),
                   ('BulletDynamics/Dynamics/btRigidBody.cpp','3b1c816def71e89212e6e3f038e9af170c85d1f10b8e4f23749b3a8b40653a80')]:
    if hashlib.sha256((orig/key).read_bytes()).hexdigest()!=digest:raise ValueError('D6 source revision changed')
# Compile the pinned D6 implementation, including the gyroscopic impulse
# functions, without introducing a second public Bullet ABI.
x=(orig/'BulletDynamics/Dynamics/btRigidBody.cpp').read_text()
gyro=x[x.index('btVector3 btRigidBody::getLocalInertia'):x.index('void btRigidBody::integrateVelocities')]
assert gyro.count('btRigidBody::')==4
(g/'gyro32.inc').write_text(x[:x.index('*/')+2]+'\n// Isolated FP32 arithmetic, private class scope adapted.\n'+gyro.replace('btRigidBody::','Local::'))
(g/'advance32.cpp').write_text((src/'advance32.cpp').read_text().replace('@ORIGINAL@',str(orig)))
edit('v1/src/state.hpp',[
 ('#include <d6h/host.h>','#include <d6v/host.h>'),
 ('    std::unique_ptr<D6HTraceV2> phasePrecision, sparePrecision;','''    std::unique_ptr<D6HTraceV2> phasePrecision, sparePrecision;
    std::unique_ptr<D6VBodyV2[]> poses;
    bool continuous=false;'''),
 ('void retirePhase(){','void retirePhase(){continuous=false;')])
edit('v1/src/advanced.cpp', [
 ('(pair && pair->ordered?1u<<28:0u);','(pair && pair->ordered?1u<<28:0u)|(pair && pair->continuous?1u<<27:0u)|\n        (pair && pair->continuous && btTwo::width(*pair,ends[0].body)==4?1u<<26:0u)|\n        (pair && pair->continuous && btTwo::width(*pair,ends[1].body)==4?1u<<25:0u);')])
edit('v2/src/internal.hpp',[('D6Status hTable(', 'D6Status vTable(uint32_t,void*);\nD6Status hTable(')])
edit('v2/src/core.cpp',[
 ('#include <d6h/host.h>','#include <d6v/host.h>'),
 ('if(id==D6H_EXT_HOST)', 'if(id==D6V_EXT_HOST)return vTable(n,out);\n        if(id==D6H_EXT_HOST)')])
edit('v2/src/host.cpp',[
 ('#include <d6h/host.h>','#include <d6v/host.h>'),
 ('const D6XStepV2* tick,uint32_t size,bool ordered){','const D6XStepV2* tick,uint32_t size,bool ordered,bool continuous=false){'),
 ('plan.ordered=ordered;', 'plan.ordered=ordered;plan.continuous=continuous;'),
 ('D6Status preciseRead(H w,','''D6Status continuousStep(H w,const D6TOptionsV2* opt,uint32_t bytes,const D6XStepV2* tick,uint32_t size){
    return runPhases(w,opt,bytes,tick,size,true,true);
}
D6Status continuousRead(H w,H j,D6VTraceV2* out,uint32_t n){
    return publish(out,n,[&](D6VTraceV2& v){
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
            const auto& s=Access::state(e.joint);
            if(!s.continuous || !s.phasePrecision || !s.poses)return D6X_NO_SAMPLE;
            v.version=D6V_ABI_V2;v.size=sizeof v;v.paired=*s.phasePrecision;
            v.body[0]=s.poses[0];v.body[1]=s.poses[1];
            return e.joint.phaseSample(v.paired.phase);
        });
    });
}
D6Status preciseRead(H w,'''),
 ('D6Status hTable(uint32_t n,void* out){','''D6Status vTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6VHostV2))return D6_BUFFER_SIZE;
    const D6VHostV2 v{D6V_ABI_V2,n,sizeof(btScalar),sizeof(D6VTraceV2),continuousStep,continuousRead};
    std::memcpy(out,&v,n);return D6_OK;
}
D6Status hTable(uint32_t n,void* out){''')])
edit(q/'btBackendPreparation.h',[
 ('    bool ordered=false;', '''    bool ordered=false,continuous=false;'''),
 ('extern thread_local Session* current;','''extern thread_local Session* current;
#if defined(BT_USE_DOUBLE_PRECISION)
extern "C" bool d6vAdvance32(const double*,const double*,double,double*);
extern "C" bool d6vLoad32(const double*,unsigned,double,double,double*);
#endif
template<class Transform> inline void copyPose(double* out,const Transform& t){
    for(int i=0;i<3;++i){
        out[i]=t.getOrigin()[i];
        for(int j=0;j<3;++j)out[3+i*3+j]=t.getBasis()[i][j];
    }
}''')])
runtime=w/'runtime/include/BulletDynamics/ConstraintSolver/btBackendPreparation.h'
assert runtime.resolve().is_relative_to(w) and runtime.is_file()
shutil.copyfile(q/'btBackendPreparation.h',runtime)
edit('v1/src/world.cpp',[
 ('s.openPhase();','''s.openPhase();
            s.continuous=pair->continuous;
            if(s.continuous){
                if(!s.poses)s.poses.reset(new D6VBodyV2[2]);
                for(int k=0;k<2;++k){
                    auto& m=s.poses[k];m=D6VBodyV2{};
                    if(auto* b=s.ends[k].body)btTwo::copyPose(m.before,b->getCenterOfMassTransform());
                }
            }'''),
 ('                t.integrated|=1u<<k;', '''                t.integrated|=1u<<k;
                if(call.continuous && s.ends[k].body){
                    auto& frame=s.poses[k];auto* body=s.ends[k].body;
                    frame.bytes=btTwo::width(call,body);frame.valid=1;
                    btTwo::copyPose(frame.after,body->getCenterOfMassTransform());
                    const auto& inv=body->getInvInertiaTensorWorld();
                    for(unsigned a=0;a<3;++a)for(unsigned b=0;b<3;++b)
                        frame.inverse[a*3+b]=inv[a][b];
                }''')])
# Apply the same precision at load formation as at the predictor. The host
# supplies already accumulated forces, torques and damped base velocities.
edit(q/'btSequentialImpulseConstraintSolver.cpp',[
 ('\t\t\tbtVector3 gyroForce(0, 0, 0);','''#ifdef BT_USE_DOUBLE_PRECISION
            auto* step9=btModeOne::group;
            if(step9 && step9->continuous && btTwo::width(*step9,body)==4){
                double in[22],delta[6];
                const auto& rot=body->getCenterOfMassTransform().getBasis();
                for(int k=0;k<3;++k){
                    for(int j=0;j<3;++j)in[3*k+j]=rot[k][j];
                    in[9+k]=body->getInvInertiaDiagLocal()[k];
                    in[12+k]=body->getAngularVelocity()[k];
                    in[15+k]=body->getTotalForce()[k];
                    in[18+k]=body->getTotalTorque()[k];
                }
                in[21]=body->getInvMass();
                const unsigned flags=body->getFlags();
                const unsigned mode=(flags&BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT?1u:0u)|
                    (flags&BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD?2u:0u)|
                    (flags&BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY?4u:0u);
                if(!btTwo::d6vLoad32(in,mode,infoGlobal.m_timeStep,infoGlobal.m_maxGyroscopicForce,delta))
                    btHook::fail("FP32 load outside source range");
                solverBody.m_externalForceImpulse.setValue(delta[0],delta[1],delta[2]);
                solverBody.m_externalTorqueImpulse.setValue(delta[3],delta[4],delta[5]);
                continue;
            }
#endif
            btVector3 gyroForce(0, 0, 0);''')])
edit(q.parent/'Dynamics/btPhysXTgsDynamicsWorld.cpp',[
 ('            if(paired->native)checkContactGroups(*this,*paired,getSolverInfo());','''            if(paired->native)checkContactGroups(*this,*paired,getSolverInfo());
            // Decide before any SI load/seed is formed. Even a native joint
            // with a currently inactive limit owns its dynamic endpoint.
            if(paired->continuous && paired->native){
                for(int k=0;k<m_constraints.size();++k){
                    auto* j=m_constraints[k];
                    if(!j->isEnabled() || paired->owners.count(j))continue;
                    for(auto* b:{&j->getRigidBodyA(),&j->getRigidBodyB()}){
                        auto it=paired->cuts.find(b);
                        if(it!=paired->cuts.end())it->second.bytes=sizeof(btScalar);
                    }
                }
            }'''),
 ('            try {integrateTransforms(dt);}', '''            try {
#ifdef BT_USE_DOUBLE_PRECISION
                bool needsSource=false;
                if(paired->continuous && !paired->contacts)
                    for(const auto& item:paired->cuts)if(item.second.bytes==4){needsSource=true;break;}
                if(needsSource){
                    // Integrate each active dynamic body once, before actions,
                    // callbacks and the existing end-of-step cache capture.
                    // Stage source transforms to reject invalid input before
                    // committing any source pose. CCD is host-owned.
                    btAlignedObjectArray<btRigidBody*> hostBodies;
                    btAlignedObjectArray<btRigidBody*> sourceBodies;
                    btAlignedObjectArray<btTransform> predictions;
                    for(int i=0;i<m_nonStaticRigidBodies.size();++i){
                        auto* b=m_nonStaticRigidBodies[i];
                        if(!b->isActive() || b->isStaticOrKinematicObject() ||
                           btTwo::width(*paired,b)!=4 || !paired->motion.count(b)){
                            hostBodies.push_back(b);continue;
                        }
                        if(b->getCcdMotionThreshold()!=0)btHook::fail("FP32 endpoint must not bypass CCD");
                        double state[12],velocity[6],out[12];
                        btTwo::copyPose(state,b->getCenterOfMassTransform());
                        for(int j=0;j<3;++j){
                            velocity[j]=b->getLinearVelocity()[j];
                            velocity[j+3]=b->getAngularVelocity()[j];
                        }
                        if(!btTwo::d6vAdvance32(state,velocity,dt,out))btHook::fail("invalid source transform");
                        sourceBodies.push_back(b);
                        predictions.push_back(btTransform(btMatrix3x3(out[3],out[4],out[5],out[6],out[7],
                            out[8],out[9],out[10],out[11]),btVector3(out[0],out[1],out[2])));
                    }
                    if(!sourceBodies.size())integrateTransforms(dt);
                    else{
                        for(int i=0;i<sourceBodies.size();++i){
                            sourceBodies[i]->setHitFraction(1);
                            sourceBodies[i]->proceedToTransform(predictions[i]);
                        }
                        integrateRigidBodyTransforms(hostBodies,dt);
                    }
                }else
#endif
                integrateTransforms(dt);
            }''')])
(w/'continuous.patch').write_text(''.join(delta))
