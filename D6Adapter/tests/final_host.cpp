// Both D6 implementations use the same host, with fresh actors for each run.
// Keep the SDK and original-project Bullet ABIs out of this executable.
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include "final_cases.hpp"
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>

namespace {
using namespace d6;
using namespace finalcase;

void ok(D6Status rc) {
    if (rc!=D6_OK) throw std::runtime_error(statusMessage(rc));
}
void verify(bool value,const char* why) {
    if (!value) throw std::runtime_error(why);
}

Parameters externalSettings(const Session& s,Mode mode) {
    Parameters p;
    ok(Parameters::defaults(s,p));
    for (int i=0;i<6;++i) ok(p.setMotion(Axis(i),Motion::Free));
    p.useForceLimits(true);
    if (mode==LockX || mode==LockTwist)
        ok(p.setMotion(mode==LockX?Axis::X:Axis::Twist,Motion::Locked));
    if (mode==LimitX) {
        ok(p.setMotion(Axis::X,Motion::Limited));
        p.enableLinearLimits(true,false);
        ok(p.setLinearLimit(Axis::X,-.0625f,.0625f,{0,0,0,2}));
    }
    if (mode==DriveX || mode==DriveTwist) {
        ok(p.setDrive(mode==DriveX?Drive::X:Drive::Twist,{0,128,16,0,0}));
        ok(p.setTarget(identityPose(),{mode==DriveX?8.f:0.f,0,0},
                                      {mode==DriveTwist?8.f:0.f,0,0}));
    }
    return p;
}

btPhysXD6Parameters builtinSettings(Mode mode) {
    btPhysXD6Parameters p;
    for (auto& axis:p.m_motion) axis=BT_CONSTRAINT_FREE;
    p.m_driveLimitsAreForces=true;
    if (mode==LockX || mode==LockTwist)
        p.m_motion[mode==LockX?BT_CONSTRAINT_X:BT_CONSTRAINT_TWIST]=BT_CONSTRAINT_LOCKED;
    if (mode==LimitX) {
        p.m_motion[BT_CONSTRAINT_X]=BT_CONSTRAINT_LIMITED;
        p.m_useLinear=true;
        p.m_linear[0].m_lower=-.0625f;
        p.m_linear[0].m_upper=.0625f;
        p.m_linear[0].m_bounceThreshold=2;
    }
    if (mode==DriveX || mode==DriveTwist) {
        btPhysXD6Drive drive;
        drive.m_damping=128;
        drive.m_forceLimit=16;
        verify(p.setDrive(mode==DriveX?BT_D6_DRIVE_X:BT_D6_DRIVE_TWIST,drive).isOk(),
               "builtin drive");
        (mode==DriveX?p.m_driveLinearVelocity:p.m_driveAngularVelocity).setX(8);
    }
    return p;
}

void attach(World& w,btRigidBody& b,float vx,float wx) {
    b.setFlags(0);
    b.setCenterOfMassTransform(btTransform::getIdentity());
    b.setDamping(0,0);
    if (b.getInvMass()>0) {
        b.setActivationState(DISABLE_DEACTIVATION);
        b.setLinearVelocity(btVector3(vx,0,0));
        b.setAngularVelocity(btVector3(wx,0,0));
    } else verify(vx==0 && wx==0,"moving static anchor");
    w.addRigidBody(&b,0,0);
}

void sample(const char* engine,const Case& c,int frame,int i,const btRigidBody& b) {
    const auto& p=b.getCenterOfMassPosition();
    const auto q=b.getOrientation();
    const auto& v=b.getLinearVelocity();
    const auto& u=b.getAngularVelocity();
    for (btScalar y:{p.y(),p.z(),q.y(),q.z(),v.y(),v.z(),u.y(),u.z()})
        verify(std::abs(double(y))<=1e-6,"off-axis solution");
    for (btScalar x:{p.x(),q.x(),q.w(),v.x(),u.x()})
        verify(std::isfinite(double(x)),"non-finite state");
    verify(std::abs(double(q.length2())-1)<=1e-5,"invalid orientation");
    emit(engine,c,frame,i,p.x(),q.x(),q.w(),v.x(),u.x());
}

void run(const Session& s,const Case& c,const char* engine,bool ext,Backend route,bool unity=false) {
    const bool tgs=route==Backend::TGS;
    const int count=c.mode==Free?0:c.mode==LimitX?2:1;
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape sphere(.125f);
    const btVector3 unit(1,1,1),zero(0,0,0);
    btRigidBody a(c.massA,nullptr,&sphere,c.massA?unit:zero), b(c.massB,nullptr,&sphere,unit);
    std::unique_ptr<btPhysXD6Constraint> builtin;
    World w(&dispatcher,&broad,&cfg);
    w.setGravity(zero);
    auto& si=w.getSolverInfo();
    verify(std::abs(double(si.m_erp)-.2)<1e-7,"unexpected default ERP");
    if (unity) si.m_erp=1; // Dedicated limit control only. Never set by the adapter.
    si.m_numIterations=4;
    si.m_splitImpulse=false;
    si.m_solverMode&=~(SOLVER_RANDMIZE_ORDER|SOLVER_USE_WARMSTARTING);
    w.setTgsIterations(4,1);
    verify(w.getTgsStatus().isOk(),"TGS settings");
    attach(w,a,c.vxA,c.wxA);
    attach(w,b,c.vxB,c.wxB);
    Joint joint;
    if (ext) {
        ok(joint.create(s,w,1,&a,&b,externalSettings(s,c.mode),route));
    } else {
        const auto& I=btTransform::getIdentity();
        builtin.reset(new btPhysXD6Constraint(a,b,I,I));
        verify(builtin->setParameters(builtinSettings(c.mode)).isOk(),"builtin settings");
        if (tgs) ok(addPhysXTGS(w,*builtin,true));
        else {
            // addBulletPGS accepts only native Bullet joint types.
            w.addConstraint(builtin.get(),true);
            verify(w.setConstraintBackend(builtin.get(),BT_CONSTRAINT_BACKEND_BULLET).isOk(),
                   "builtin PGS registration");
        }
    }
    for (int frame=1;frame<=steps;++frame) {
        verify(w.stepSimulation(dt,1,dt)==1 && w.lastStatus()==D6_OK &&
               w.getTgsStatus().isOk(),"simulation step");
        verify(w.getNumConstraints()==1 && !dispatcher.getNumManifolds(),"topology");
        auto* owner=w.getConstraint(0);
        verify(owner && owner->isEnabled() &&
               w.getConstraintBackend(owner)==(tgs?BT_CONSTRAINT_BACKEND_PHYSX_TGS:
                                                  BT_CONSTRAINT_BACKEND_BULLET),"routing");
        verify(w.getTgsPreparedRowCount()==(tgs?count:0) &&
               (!tgs || !w.getBulletPreparedJointRowCount()) &&
               !w.getBulletPreparedContactRowCount() && !w.getInterleavedIterationCount(),
               "unexpected solver rows");
        if (ext) {
            JointInfo info;
            D6InputV1 input;
            D6BatchV1 batch;
            ok(joint.info(info));
            ok(joint.lastPrepared(input,batch));
            verify(info.backend==route && !info.broken && info.feedbackValid &&
                   info.completed==unsigned(frame) && info.prepareCalls==unsigned(frame) &&
                   batch.count==unsigned(count),"external D6 accounting");
        } else {
            verify(builtin.get()==owner && builtin->getStatus().isOk() && !builtin->isBroken(),
                   "builtin D6 state");
        }
        sample(engine,c,frame,0,a);
        sample(engine,c,frame,1,b);
    }
    if (ext) ok(joint.destroy());
    else w.removeConstraint(builtin.get());
    verify(!w.getNumConstraints(),"constraint release");
    w.removeRigidBody(&b);
    w.removeRigidBody(&a);
}
}

int main(int argc,char** argv) try {
    if (argc!=2) return 2;
    d6::Module module;
    d6::Session s;
    ok(module.open(argv[1]));
    ok(module.acquire(s));
    for (const auto& c:finalcase::cases)
        for (bool ext:{true,false})
            for (bool tgs:{false,true}) {
                const char* engine=ext?(tgs?"ext_tgs":"ext_pgs"):(tgs?"builtin_tgs":"builtin_pgs");
                try {
                    run(s,c,engine,ext,tgs?d6::Backend::TGS:d6::Backend::PGS);
                } catch (...) {
                    std::fprintf(stderr,"%s/%s: ",engine,c.name);
                    throw;
                }
            }
    for (const auto& c:finalcase::cases) if (c.mode==LimitX)
        for (bool ext:{true,false}) run(s,c,ext?"ext_erp1":"builtin_erp1",ext,d6::Backend::PGS,true);
    s.reset();
    ok(module.close());
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"%s\n",e.what());
    return 1;
}
