// Independent one-step impulse balances plus a sustained load and reversal.
// Run each case with the SI observer and again with the stock world solver.
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include "../examples/pgs_joints.hpp"
#include "pgs_probe.hpp"
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <typeinfo>

namespace {
using namespace d6;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#x); } } while(0)
const btVector3 zero(0,0,0),X(1,0,0),Y(0,1,0);
const btScalar dt=btScalar(1)/64;
using namespace pgs;
const int jointRows[]={3,5,4,6,1,0};
enum Trial { Positive,Reverse,Load,Detached,Axes,Run,Passive };
const char* variants[]={"positive","negative","load","detached","axes","sustained","passive"};
const int duration=128;

void close(const btVector3& a,const btVector3& b,btScalar tolerance=btScalar(3e-5)) {
    if (!((a-b).length()<=tolerance*(1+b.length()))) {
        std::fprintf(stderr,"actual=(%.10g %.10g %.10g) expected=(%.10g %.10g %.10g)\n",
            double(a.x()),double(a.y()),double(a.z()),double(b.x()),double(b.y()),double(b.z()));
        throw std::runtime_error("vector mismatch");
    }
}

const std::type_info* nativeTypes[]={&typeid(btPoint2PointConstraint),&typeid(btHingeConstraint),
    &typeid(btSliderConstraint),&typeid(btFixedConstraint),&typeid(btGeneric6DofConstraint)};

struct Frame {
    int unloaded=0;
    btVector3 drive{0,0,0},native{0,0,0},tangent{0,0,0},v{0,0,0},v2{0,0,0},omega{0,0,0};
};

btVector3 manifold(btCollisionDispatcher& dispatcher,btRigidBody& driver,btRigidBody& plane,
                   const btVector3& center,Frame& f) {
    CHECK(dispatcher.getNumManifolds()==1);
    const auto& p=*dispatcher.getManifoldByIndexInternal(0);
    CHECK(p.getNumContacts()>=1);
    CHECK((p.getBody0()==&driver && p.getBody1()==&plane) ||
          (p.getBody0()==&plane && p.getBody1()==&driver));
    const btScalar sign=p.getBody0()==&driver?1:-1;
    btVector3 torque=zero;
    for (int k=0;k<p.getNumContacts();++k) {
        const auto& cp=p.getContactPoint(k);
        const auto normal=cp.m_normalWorldOnB*(sign*cp.m_appliedImpulse);
        const auto friction=(cp.m_lateralFrictionDir1*cp.m_appliedImpulseLateral1+
                             cp.m_lateralFrictionDir2*cp.m_appliedImpulseLateral2)*sign;
        CHECK(normal.y()>=0 && btFabs(cp.m_combinedFriction-driver.getFriction()*plane.getFriction())<1e-6);
        // For rolling, a cached separated point can unload during SI. A
        // nonpositive normal skips the friction update in Bullet, so the
        // previous iteration's accumulated lateral impulse can remain.
        if (cp.m_appliedImpulse>0 || driver.getInvInertiaDiagLocal().z()==0)
            CHECK(friction.length()<=cp.m_combinedFriction*cp.m_appliedImpulse+btScalar(1e-5));
        else if (friction.length()>btScalar(1e-5)) ++f.unloaded;
        f.native+=normal;
        f.tangent+=friction;
        const auto pos=sign>0?cp.getPositionWorldOnA():cp.getPositionWorldOnB();
        torque+=(pos-center).cross(normal+friction);
    }
    CHECK(f.native.y()>0);
    return torque;
}

void analytic(Case kind,Trial trial,const Frame& f,const btRigidBody& other) {
    const btScalar sign=trial==Reverse?-1:1;
    const bool alone=trial==Detached;
    if (kind!=Contact) {
        // jD=8*sign-2*v. Momentum of both unit masses gives 2*v=u+jD.
        const btScalar u=trial==Load?-1:0;
        const btScalar bias=trial==Passive?1:0; // ERP=.25, gap=1/16, dt=1/64
        const btScalar v=alone?btScalar(8)/3:(8*sign+u+bias)/4;
        const btScalar jd=8*sign-2*v;
        close(f.drive,Y*jd);
        const btScalar x=trial==Axes && kind!=Slider && kind!=Generic?btScalar(.5):0;
        close(f.native,alone?zero:Y*(u-v+bias)+X*x);
        if (trial!=Axes) {
            close(f.v,Y*v);
            close(f.v2,alone?zero:Y*(v-bias));
        } else {
            // A free X translation and a free X rotation are different tests.
            const bool freeX=kind==Slider || kind==Generic;
            const bool freeR=freeX || kind==Point;
            close(f.v,Y*v+X*(freeX?0:btScalar(.5)));
            close(f.v2,Y*v+X*(freeX?1:btScalar(.5)));
            close(f.omega,X*(freeR?0:btScalar(.5)));
            close(other.getAngularVelocity(),X*(freeR?1:btScalar(.5)));
        }
    } else {
        // k=512,d=24,h=1/64. jD=(goalX,-1/4)-v/2. For sliding
        // jT=-sign*mu*jN. The low target instead needs static friction.
        const btScalar vx=trial==Axes?0:sign*((trial==Load||alone)?btScalar(1)/3:btScalar(.25));
        const btScalar vy=alone?-btScalar(1)/6:0;
        const btScalar fx=trial==Axes?btScalar(1)/16:sign*btScalar(.5);
        close(f.v,X*vx+Y*vy);
        close(f.drive,X*fx-Y*btScalar(.25)-f.v*btScalar(.5));
        close(f.native,alone?zero:Y*btScalar(.25));
        close(f.tangent,alone || trial==Load?zero:X*(trial==Axes?-btScalar(1)/16:-sign*btScalar(.125)));
    }
}

void observeStep(const observe::Probe& p,const Frame& f,Case kind,Trial trial,bool typed,int step) {
    const bool hit=kind==Contact && trial!=Detached;
    CHECK(p.valid && p.groups==1 && !p.sweeps.empty());
    const auto& last=p.sweeps.back();
    for (const auto& s:p.sweeps) {
        CHECK(s.shared>=0 && s.shared==last.shared);
        CHECK(s.drives==(kind==Contact?2:1));
        CHECK(s.joints==(trial==Detached?0:jointRows[kind]));
        CHECK(s.tangents==2*s.normals);
        if (hit && trial==Run) CHECK(s.normals>=1);
        else CHECK(s.normals==int(hit));
        // Unit inverse mass. These are accumulated impulses on the same
        // solver body, including warm-start contributions.
        close(s.delta,s.drive+s.joint+s.normal+s.friction);
        if (!step && (trial<=Load || trial==Passive)) {
            std::printf("sweep %s %s %s %d %d %d %d %d %d %d %.10g %.10g %.10g %.10g %.10g %.10g\n",
                names[kind],typed?"referenced":"connector",variants[trial],p.groups,s.iteration,s.shared,
                s.drives,s.joints,s.normals,s.tangents,double(s.drive.x()),double(s.drive.y()),
                double((s.joint+s.normal).y()),double(s.friction.x()),double(s.delta.x()),double(s.delta.y()));
        }
    }
    CHECK(last.retained==f.unloaded);
    close(last.drive,f.drive);
    close(last.joint+last.normal,f.native);
    close(last.friction,f.tangent);
    if (trial==Positive || trial==Reverse) {
        const auto& first=p.sweeps.front();
        CHECK(p.sweeps.size()>1 && f.drive.length()>0 && f.native.length()>0);
        CHECK((last.drive-first.drive).length()>btScalar(.01));
        CHECK((last.normal+last.joint-first.normal-first.joint).length()>btScalar(.01));
        if (hit) CHECK((last.friction-first.friction).length()>btScalar(.01));
    }
}

std::vector<Frame> run(const Session& session,Case kind,Trial trial,bool typed,bool trace) {
    const bool hit=kind==Contact,alone=trial==Detached;
    const int steps=trial==Run?duration:1;
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape sphere(.5f);
    btStaticPlaneShape plane(Y,0);
    btVector3 inertia=hit?zero:btVector3(1,1,1);
    if (hit && trial==Run) sphere.calculateLocalInertia(1,inertia);
    btRigidBody driver(1,nullptr,&sphere,inertia);
    btRigidBody other(hit?0:1,nullptr,hit?static_cast<btCollisionShape*>(&plane):&sphere,hit?zero:inertia);
    btJointFeedback fb{};
    std::unique_ptr<btTypedConstraint> native(alone?nullptr:makeJoint(kind,driver,other));
    observe::Probe probe;
    std::unique_ptr<btPhysXTgsDynamicsWorld> scene;
    if (typed) scene.reset(new World(&dispatcher,&broad,&cfg));
    else scene.reset(new btPhysXTgsDynamicsWorld(&dispatcher,&broad,&cfg));
    auto& w=*scene;
    CHECK(typeid(*w.getConstraintSolver())==typeid(btSequentialImpulseConstraintSolver));
    if (trace) w.setConstraintSolver(&probe);
    const btVector3 gravity=hit && trial==Run?-8*Y:zero;
    w.setGravity(gravity);
    auto& si=w.getSolverInfo();
    si.m_numIterations=32;
    if (trial==Passive) {
        si.m_erp=btScalar(.25);
        auto* motor=static_cast<btGeneric6DofConstraint*>(native.get())->getTranslationalLimitMotor();
        motor->m_enableMotor[1]=false;
        other.setCenterOfMassPose(Y*btScalar(.0625),btQuaternion::getIdentity());
    }
    si.m_minimumSolverBatchSize=1;
    si.m_solverMode|=SOLVER_USE_2_FRICTION_DIRECTIONS|SOLVER_USE_WARMSTARTING;
    si.m_solverMode&=~(SOLVER_RANDMIZE_ORDER|SOLVER_INTERLEAVE_CONTACT_AND_FRICTION_CONSTRAINTS);
    driver.setActivationState(DISABLE_DEACTIVATION);
    other.setActivationState(DISABLE_DEACTIVATION);

    Parameters p;
    CHECK(Parameters::defaults(session,p)==D6_OK);
    p.useForceLimits(true);
    auto target=identityPose();
    if (hit) {
        driver.setCenterOfMassPose(Y*btScalar(.5),btQuaternion::getIdentity());
        driver.setFriction(trial==Load?0:btScalar(.5));
        other.setFriction(1);
        auto anchor=identityPose();
        anchor.p.y=.5f;
        CHECK(p.setFrame(0,FrameSpace::World,anchor)==D6_OK);
        for (const auto axis:{Drive::X,Drive::Y})
            CHECK(p.setDrive(axis,{512,24,128,0,1})==D6_OK);
        target.p={trial==Axes?1.f/128:trial==Run?.25f:trial==Reverse?-1.f/16:1.f/16,-1.f/32,0};
    } else {
        CHECK(p.setDrive(Drive::Y,{4096,64,1024,0,1})==D6_OK);
        target.p.y=trial==Reverse?-.125f:.125f;
        if (trial==Load) other.setLinearVelocity(-Y);
        if (trial==Axes) { other.setLinearVelocity(X); other.setAngularVelocity(X); }
    }
    CHECK(p.setTarget(target,{0,0,0},{0,0,0})==D6_OK);
    w.addRigidBody(&driver,1,hit?1:0);
    if (native) CHECK(addBulletPGS(w,*native)==D6_INVALID && w.getNumConstraints()==0);
    if (!alone) w.addRigidBody(&other,1,hit?1:0);
    Joint j;
    if (typed) CHECK(j.createReferenced(session,static_cast<World&>(w),601,nullptr,&driver,p,Backend::PGS)==D6_OK);
    else CHECK(j.create(session,w,601,nullptr,&driver,p,Backend::PGS)==D6_OK);
    btTypedConstraint* ext=typed?static_cast<btTypedConstraint*>(j.coordinate()):w.getConstraintLifecycle().find(601);
    CHECK(ext && w.getConstraintBackend(ext)==BT_CONSTRAINT_BACKEND_BULLET);
    CHECK(addBulletPGS(w,*ext)==D6_UNSUPPORTED);
    if (native) {
        CHECK(typeid(*native)==*nativeTypes[kind]);
        native->setJointFeedback(&fb);
        native->enableFeedback(true);
        CHECK(addBulletPGS(w,*native,true)==D6_OK);
        CHECK(addBulletPGS(w,*native,true)==D6_BUSY);
        CHECK(w.getConstraintBackend(native.get())==BT_CONSTRAINT_BACKEND_BULLET);
    }
    CHECK(w.getNumConstraints()==1+int(bool(native)));
    CHECK(w.getConstraintBackend(nullptr)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
    std::vector<Frame> frames;
    int positive=0,negative=0,unloaded=0;
    for (int step=0;step<steps;++step) {
        if (step==duration/2) {
            target.p.x=-target.p.x; target.p.y=hit?target.p.y:-target.p.y;
            CHECK(p.setTarget(target,{0,0,0},{0,0,0})==D6_OK && j.update(p)==D6_OK);
        }
        const auto before=driver.getLinearVelocity(),u=other.getLinearVelocity();
        const auto spin=driver.getAngularVelocity(),center=driver.getCenterOfMassPosition();
        const btVector3 load=trial==Run && !hit?Y*(step<duration/2?-8:8):zero;
        if (native) other.applyCentralForce(load);
        if (trace) probe.start(ext,native.get(),driver,other);
        CHECK(w.stepSimulation(dt,0)==1 && w.getTgsStatus().isOk());
        CHECK(!w.getTgsPreparedRowCount() && !w.getInterleavedIterationCount());
        CHECK(w.getConstraintBackend(ext)==BT_CONSTRAINT_BACKEND_BULLET);
        JointInfo info;
        CHECK(j.info(info)==D6_OK && info.feedbackValid && info.lastStatus==D6_OK);
        CHECK(!info.broken && info.backend==Backend::PGS && info.prepareCalls==uint64_t(step+1));
        D6InputV1 input;
        D6BatchV1 raw;
        CHECK(j.lastPrepared(input,raw)==D6_OK && raw.count==(hit?2u:1u));
        for (unsigned k=0;k<raw.count;++k) CHECK(raw.rows[k].kind==D6_ROW_DRIVE);
        Frame f;
        f.drive=info.forceB*dt;
        f.v=driver.getLinearVelocity();
        f.v2=other.getLinearVelocity();
        f.omega=driver.getAngularVelocity();
        if (native) {
            f.native=fb.m_appliedForceBodyA*dt;
            close(f.native,-fb.m_appliedForceBodyB*dt);
            close(f.v2-u,load*dt-f.native);
        }
        if (hit && !alone) {
            const auto angular=manifold(dispatcher,driver,other,center,f);
            if (trial==Run) close((f.omega-spin)*inertia.z(),angular);
        } else CHECK(dispatcher.getNumManifolds()==0);
        close(f.v-before,f.drive+f.native+f.tangent+gravity*dt);
        if (trace) observeStep(probe,f,kind,trial,typed,step);
        if (trial!=Run) analytic(kind,trial,f,other);
        const btScalar reaction=hit?f.tangent.x():f.native.y();
        if (reaction>1e-5) ++positive;
        if (reaction<-1e-5) ++negative;
        unloaded+=f.unloaded;
        frames.push_back(f);
    }
    if (trial==Run) {
        CHECK(positive>0 && negative>0);
        if (hit) {
            CHECK(frames.front().omega.length()>0);
            std::printf("rolling %s trace=%d unloaded=%d\n",typed?"referenced":"connector",trace,unloaded);
        }
    }
    if (native) w.removeConstraint(native.get());
    CHECK(j.destroy()==D6_OK && !w.getNumConstraints());
    if (!alone) w.removeRigidBody(&other);
    w.removeRigidBody(&driver);
    return frames;
}

void exercise(const Session& session,Case kind,bool typed) {
    unsigned long count=0;
    for (auto t:{Positive,Reverse,Load,Detached,Axes,Run,Passive}) {
        if (t==Passive && kind!=Generic) continue;
        std::printf("checking %s %s %s\n",names[kind],typed?"referenced":"connector",variants[t]);
        const auto observed=run(session,kind,t,typed,true);
        const auto stock=run(session,kind,t,typed,false);
        CHECK(observed.size()==stock.size());
        for (size_t i=0;i<stock.size();++i) {
            const auto& a=observed[i];
            const auto& b=stock[i];
            CHECK(a.unloaded==b.unloaded && a.drive==b.drive && a.native==b.native && a.tangent==b.tangent);
            CHECK(a.v==b.v && a.v2==b.v2 && a.omega==b.omega);
        }
        count+=stock.size();
    }
    std::printf("pgs_pass %s %s trials=%d observed=%lu stock=%lu\n",names[kind],
                typed?"referenced":"connector",kind==Generic?7:6,count,count);
}
}
int main(int argc,char** argv) try {
    if (argc!=3) return 2;
    Module module;
    Session session;
    CHECK(module.open(argv[1])==D6_OK && module.acquire(session)==D6_OK);
    bool ran=false;
    for (auto kind:{Point,Hinge,Slider,Fixed,Generic,Contact}) {
        if (std::strcmp(argv[2],names[kind])!=0 && std::strcmp(argv[2],"all")!=0) continue;
        for (bool typed:{false,true}) exercise(session,kind,typed);
        ran=true;
    }
    session.reset();
    CHECK(ran && module.close()==D6_OK);
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"native_pgs failure: %s\n",e.what());
    return 1;
}
