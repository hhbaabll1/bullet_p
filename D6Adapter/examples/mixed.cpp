// Loaded D6 joint and host-only reference. Static base at origin, identity local frames.
#ifdef D6_WITH_ADAPTER
#include <d6adapter/joint.hpp>
#endif
#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h"
#include <cstdio>
#include <cmath>
#include <algorithm>
#include <vector>
#include <stdexcept>
#define REQUIRE(c) do {if (!(c)) throw std::runtime_error(#c);} while(0)

struct Params {float x=.5f,stiffness=120.f,damping=24.f,cap=100.f;};
static btTransform at(btScalar x) {return btTransform(btQuaternion::getIdentity(),btVector3(x,0,0));}
struct Sample {double x,v,p,q;};
static std::vector<Sample> run(
#ifdef D6_WITH_ADAPTER
    d6::Module& module,d6::Session& session,
#endif
    bool external,bool d6Tgs,bool useP2P,bool useFixed) {
    constexpr auto SI=BT_CONSTRAINT_BACKEND_BULLET, TGS=BT_CONSTRAINT_BACKEND_PHYSX_TGS;
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatch(&cfg);
    btDbvtBroadphase broad;
    Params params0;
#ifndef D6_WITH_ADAPTER
    REQUIRE(!external);
#endif
    btSphereShape ball(btScalar(.1));
    btVector3 inertia(.01,.01,.01);
    btRigidBody base(0,nullptr,&ball),m(1,nullptr,&ball,inertia),p(1,nullptr,&ball,inertia),q(1,nullptr,&ball,inertia);
    p.setCenterOfMassTransform(at(1));q.setCenterOfMassTransform(at(-1));
    btPoint2PointConstraint p2p(m,p,btVector3(1,0,0),btVector3(0,0,0));
    btPhysXFixedConstraint fixed(m,q,at(-1),at(0));
    btPhysXD6Constraint builtin(base,m,at(0),at(0));
    btPhysXTgsDynamicsWorld w(&dispatch,&broad,&cfg);
    w.setGravity(btVector3(0,0,0));w.setTgsIterations(8,2);w.getSolverInfo().m_numIterations=10;
    for(auto* r:{&base,&m,&p,&q}) {r->setActivationState(DISABLE_DEACTIVATION);w.addRigidBody(r,1,0);}
    btTypedConstraint* hostJoint=&builtin;
    const auto backend=d6Tgs?TGS:SI;
#ifdef D6_WITH_ADAPTER
    d6::Joint joint;
    const auto route=d6Tgs?d6::Backend::TGS:d6::Backend::PGS;
    if (external) {
        d6::Parameters params;
        REQUIRE(d6::Parameters::defaults(session,params)==D6_OK);
        for (auto axis : {d6::Axis::Y,d6::Axis::Z,d6::Axis::Twist,d6::Axis::Swing1,d6::Axis::Swing2})
            REQUIRE(params.setMotion(axis,d6::Motion::Locked)==D6_OK);
        D6Pose target=d6::identityPose();
        target.p.x=params0.x;
        REQUIRE(params.setTarget(target,{0,0,0},{0,0,0})==D6_OK);
        D6Drive drive={params0.stiffness,params0.damping,params0.cap,0,1};
        REQUIRE(params.setDrive(d6::Drive::X,drive)==D6_OK);
        const auto rc=joint.create(session,w,601,&base,&m,params,route);
        if (rc!=D6_OK) std::fprintf(stderr,"create: %s\n",d6::statusMessage(rc));
        REQUIRE(rc==D6_OK && joint.alive());
        hostJoint=w.getConstraintLifecycle().find(601);
        REQUIRE(hostJoint);
        session.reset();
        REQUIRE(module.close()==D6_BUSY);
    } else
#endif
    {
        btPhysXD6Parameters params;
        params.m_motion[0]=BT_CONSTRAINT_FREE; params.m_driveLimitsAreForces=true;
        params.m_drivePose=at(params0.x);
        btPhysXD6Drive drive;drive.m_damping=params0.damping;drive.m_stiffness=params0.stiffness;
        drive.m_forceLimit=params0.cap;drive.m_outputForce=true;
        REQUIRE(params.setDrive(BT_D6_DRIVE_X,drive).isOk());
        REQUIRE(builtin.setParameters(params).isOk());
        w.addConstraint(hostJoint,true);REQUIRE(w.setConstraintBackend(hostJoint,backend).isOk());
    }
    if(useP2P){w.addConstraint(&p2p,true);REQUIRE(w.setConstraintBackend(&p2p,SI).isOk());}
    if(useFixed){w.addConstraint(&fixed,true);REQUIRE(w.setConstraintBackend(&fixed,TGS).isOk());}
    int calls=0,bi=0,tg=0,overlap=0;double gap=0,force=0;
    std::vector<Sample> trace;
    for(int i=0;i<512;++i){
        if(useP2P)p.applyCentralForce(btVector3(-2,0,0));
        if(useFixed)q.applyCentralForce(btVector3(-2,0,0));
        REQUIRE(w.stepSimulation(btScalar(1)/128,0)==1);
        if(!w.getTgsStatus().isOk())std::fprintf(stderr,"status: %s\n",w.getTgsStatus().m_message);
        REQUIRE(w.getTgsStatus().isOk()&&w.getConstraintBackend(hostJoint)==backend);
#ifdef D6_WITH_ADAPTER
        if(external) {
            d6::JointInfo info;
            REQUIRE(joint.info(info)==D6_OK && info.id==601 && info.backend==route);
            REQUIRE(info.lastStatus==D6_OK && info.hasLastBatch && !info.broken);
            REQUIRE(info.prepareCalls==static_cast<uint64_t>(i+1));
            calls=static_cast<int>(info.prepareCalls);
            REQUIRE(std::isfinite(info.force.length()) && std::isfinite(info.torque.length()));
            force=std::max(force,double(info.force.length()));
        }
#endif
        bi=std::max(bi,w.getBulletPreparedJointRowCount());
        tg=std::max(tg,w.getTgsPreparedRowCount());
        overlap+=int(w.getInterleavedIterationCount()>0);
        const double x=m.getCenterOfMassPosition().x(),y=p.getCenterOfMassPosition().x()-1,z=q.getCenterOfMassPosition().x()+1;
        REQUIRE(std::isfinite(x+y+z) && std::isfinite(m.getLinearVelocity().x()));
        if(useP2P)gap=std::max(gap,std::abs(x-y));
        if(useFixed)gap=std::max(gap,std::abs(x-z));
        trace.push_back({x,m.getLinearVelocity().x(),y,z});
    }
    double expected=.5-2.*(int(useP2P)+int(useFixed))/120.;
    std::printf("%s d6=%s nativeP2P=%d tgsFixed=%d calls=%d x=%.8f expected=%.8f gapPeak=%.8g forcePeak=%.8g bulletRows=%d tgsRows=%d interleavedSteps=%d\n",
        external?"external":"builtin",d6Tgs?"TGS":"PGS",useP2P,useFixed,calls,trace.back().x,expected,gap,force,bi,tg,overlap);
#ifdef D6_WITH_ADAPTER
    if(external) {
        REQUIRE(joint.destroy()==D6_OK && !joint.alive() && !w.getConstraintLifecycle().find(601));
    } else
#endif
    {
        w.removeConstraint(&builtin);
    }
    if(useFixed)w.removeConstraint(&fixed);
    if(useP2P)w.removeConstraint(&p2p);
    for(auto* r:{&q,&p,&m,&base})w.removeRigidBody(r);
    REQUIRE(!external||(force>.1&&calls==512));
    REQUIRE(std::abs(trace.back().x-expected)<.005&&gap<.005);
    if(d6Tgs||useFixed) {
        REQUIRE(tg==(d6Tgs?6:0)+(useFixed?6:0));
        if(useP2P||!d6Tgs)REQUIRE(bi==(d6Tgs?3:9)&&overlap==512);
        else REQUIRE(!bi&&!overlap);
    } else REQUIRE(!tg&&!overlap);
    return trace;
}
#ifdef D6_WITH_ADAPTER
int main(int argc,char** argv) {
    if (argc!=2) { std::fprintf(stderr,"Usage: %s /absolute/path/libD6Prep.so\n",argv[0]);return 2; }
    d6::Module module;
    auto rc=module.open(argv[1]);
    if (rc!=D6_OK) { std::fprintf(stderr,"D6 load failed: %s\n",d6::statusMessage(rc));return 3; }
    int fails=0;
    for(int mode=0;mode<4;++mode) try {
        d6::Session session;
        REQUIRE(module.acquire(session)==D6_OK);
        const auto a=run(module,session,true,mode%2,mode!=1,mode!=0);
        const auto b=run(module,session,false,mode%2,mode!=1,mode!=0);
        double dx=0,dv=0;
        for(size_t i=0;i<a.size();++i){
            dx=std::max({dx,std::abs(a[i].x-b[i].x),std::abs(a[i].p-b[i].p),std::abs(a[i].q-b[i].q)});
            dv=std::max(dv,std::abs(a[i].v-b[i].v));
        }
        std::printf("external_vs_builtin maxDx=%.9g maxDv=%.9g\n",dx,dv);
        REQUIRE(dx<1e-4&&dv<.002);
    }catch(const std::exception& e){std::fprintf(stderr,"case %d: %s\n",mode,e.what());++fails;}
    return module.close()==D6_OK && !fails ? 0 : 1;
}
#else
int main() {
    for(int mode=0;mode<4;++mode) run(false,mode%2,mode!=1,mode!=0);
}
#endif
