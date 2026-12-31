// A rejected post-tick has already consumed the platform pose. Retry the
// unchanged motion-state target, then let the platform settle for one step.
#include <d6l/host.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include "world_fixture.hpp"

namespace {
D6THostV2 phases{};
D6LHostV2 life{};
const btVector3 one(1,1,1),X(1,0,0),Y(0,1,0);
const auto id=btTransform::getIdentity();
bool cross=false,rotation=false;
int sign=1,records=0,calls=0;
double observed=0;
const char* stage="init";

struct Scene:Case {
    btDefaultMotionState target;
    btStaticPlaneShape plane{Y,0};
    btRigidBody support{0,&target,&plane,zero},b{1,nullptr,&shape,one},c{1,nullptr,&shape,one};
    btPoint2PointConstraint point{body,b,zero,zero};
    btPhysXFixedConstraint fixed{b,c,id,id};
    Scene(){
        sim.setTgsIterations(32,32);sim.setTgsNativeFloatArithmetic(false);
        auto& si=sim.getSolverInfo();si.m_numIterations=64;
        si.m_solverMode=SOLVER_USE_2_FRICTION_DIRECTIONS|SOLVER_DISABLE_VELOCITY_DEPENDENT_FRICTION_DIRECTION;
        const btTransform pose(btQuaternion::getIdentity(),btVector3(0,.5f,1));
        for(auto* p:{&body,&b,&c}){
            p->setFlags(0);p->setActivationState(DISABLE_DEACTIVATION);
            p->setCenterOfMassTransform(pose);p->setInterpolationWorldTransform(pose);
        }
        if(cross){
            sim.addRigidBody(&b,1,0);sim.addRigidBody(&c,1,0);
            OK(d6::addBulletPGS(sim,point,true));OK(d6::addPhysXTGS(sim,fixed,true));
        }
        d.desc.frame[0].p.y=.5f;d.desc.frame[0].p.z=1;
        d.desc.axis[0].motion=D6_FREE;
        d.desc.axis[1].drive={0,128,128,0,1};d.desc.axis[1].target_velocity=-4;
        create();
        support.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
        support.setActivationState(DISABLE_DEACTIVATION);
        support.setFriction(1);body.setFriction(1);sim.addRigidBody(&support,1,1);
        body.applyCentralForce(-4*Y);body.applyTorque(.25f*Y);
        const btScalar amount=btScalar(sign*.5*step.dt);
        if(rotation)target.m_graphicsWorldTrans.setRotation(btQuaternion(Y,amount));
        else target.m_graphicsWorldTrans.setOrigin(X*amount);
    }
    double speed()const{
        return rotation?support.getAngularVelocity().y():support.getLinearVelocity().x();
    }
    D6Status advance(){
        D6TOptionsV2 o{D6T_ABI_V2,sizeof o,32,32,
            unsigned(D6T_NATIVE)|D6T_CONTACTS|D6T_RESTART|D6T_KINEMATIC_CONTACTS,0};
        if(cross)o.flags|=D6T_INTERLEAVED;
        return phases.step(w,&o,sizeof o,&step,sizeof step);
    }
    double normal(){
        CHECK(dispatcher.getNumManifolds()==1);
        auto* m=dispatcher.getManifoldByIndexInternal(0);CHECK(m->getNumContacts()==1);
        return m->getContactPoint(0).m_appliedImpulse;
    }
    void match(const Scene& ref)const{
        auto same=[](const btRigidBody& a,const btRigidBody& b){
            CHECK(a.getCenterOfMassTransform()==b.getCenterOfMassTransform());
            CHECK(a.getInterpolationWorldTransform()==b.getInterpolationWorldTransform());
            CHECK(a.getLinearVelocity()==b.getLinearVelocity() && a.getAngularVelocity()==b.getAngularVelocity());
            CHECK(a.getInterpolationLinearVelocity()==b.getInterpolationLinearVelocity());
            CHECK(a.getInterpolationAngularVelocity()==b.getInterpolationAngularVelocity());
            CHECK(a.getTotalForce()==b.getTotalForce() && a.getTotalTorque()==b.getTotalTorque());
            CHECK(a.getActivationState()==b.getActivationState());
        };
        same(body,ref.body);same(support,ref.support);
        if(cross){same(b,ref.b);same(c,ref.c);}
        CHECK(target.m_graphicsWorldTrans==ref.target.m_graphicsWorldTrans);
    }
    void finish(){
        sim.removeRigidBody(&support);
        if(cross){
            sim.removeConstraint(&fixed);sim.removeConstraint(&point);
            sim.removeRigidBody(&c);sim.removeRigidBody(&b);
        }
        close();
    }
};
void reject(btDynamicsWorld* sim,btScalar){
    auto& scene=*static_cast<Scene*>(sim->getWorldUserInfo());
    observed=scene.speed();
    if(scene.normal()>.1 && scene.body.getLinearVelocity().x()*sign>0)++calls;
    throw std::runtime_error("post-contact cancellation");
}
void run(){
    stage="cancel";Scene subject,ref;calls=0;
    OK(life.protect(subject.w,1));
    subject.sim.setInternalTickCallback(reject,&subject);
    CHECK(subject.advance()!=D6_OK);
    subject.sim.setInternalTickCallback(nullptr);
    CHECK(calls==1 && observed*sign>.45);
    subject.match(ref);
    CHECK(subject.speed()==0 && subject.support.getCenterOfMassTransform()==id);
    CHECK(subject.body.getTotalForce()==-4*Y && subject.body.getTotalTorque()==.25f*Y);
    D6LStatsV2 stats{};OK(life.stats(subject.w,&stats,sizeof stats));
    CHECK(!stats.committed && stats.rolled_back==1 && !stats.failed);
    stage="retry";OK(ref.advance());OK(subject.advance());subject.match(ref);
    CHECK(subject.speed()==observed && subject.normal()==ref.normal() && subject.normal()>.1);
    CHECK(subject.body.getLinearVelocity().x()*sign>0);
    CHECK(subject.support.getCenterOfMassTransform()==subject.target.m_graphicsWorldTrans);
    CHECK(subject.body.getTotalForce()==zero && subject.body.getTotalTorque()==zero);
    const double vx=subject.body.getLinearVelocity().x(),n=subject.normal();
    stage="settle";OK(ref.advance());OK(subject.advance());subject.match(ref);
    CHECK(std::abs(subject.speed())<1e-6);
    OK(life.stats(subject.w,&stats,sizeof stats));
    CHECK(stats.committed==2 && stats.rolled_back==1 && !stats.failed);
    std::fprintf(out,"%s,%d,%d,%.17g,%.17g,%.17g,%.17g\n",
        cross?"3A":"1",int(rotation),sign,observed,vx,n,subject.speed());
    ++records;OK(life.protect(subject.w,0));subject.finish();ref.finish();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"route,rotation,sign,target_speed,retry_vx,normal,settled_speed\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    OK(d6l_query(D6L_ABI_V2,sizeof life,&life));
    for(bool a:{false,true})for(bool b:{false,true})for(int s:{-1,1}){
        cross=a;rotation=b;sign=s;run();
    }
    CHECK(records==8);OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("PLATFORM PASS retries=%d settled=%d\n",records,records);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"platform cross=%d rotation=%d sign=%d stage=%s calls=%d observed=%.15g %s\n",
        int(cross),int(rotation),sign,stage,calls,observed,e.what());return 1;
}
