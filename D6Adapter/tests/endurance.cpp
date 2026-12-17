// A closed three-body frame. The two welds have distinct, off-centre
// attachment points. A preloaded distance spring closes the B-C edge.
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btFixedConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <BulletDynamics/ConstraintSolver/btDistanceConstraint.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <vector>

namespace {
using namespace d6;
constexpr unsigned count=10240,block=1024,capacity=17;
const btScalar dt=btScalar(1)/256;
const btVector3 zero(0,0,0),X(1,0,0),unit(1,1,1);
const btVector3 ab(-.5f,-.25f,0),ac(.5f,-.25f,0);
const char* scenario="";
unsigned frame=0;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#x); } } while (0)

void bounded(double x,double upper,const char* name) {
    if (!std::isfinite(x) || x>upper) {
        std::fprintf(stderr,"%s=%.12g bound=%.12g ",name,x,upper);
        throw std::runtime_error("endurance bound");
    }
}
btTransform local(const btVector3& v) {
    return btTransform(btQuaternion::getIdentity(),v*btScalar(.5));
}
btRigidBody::btRigidBodyConstructionInfo init(btCollisionShape* shape,const btVector3& p) {
    btRigidBody::btRigidBodyConstructionInfo ci(1,nullptr,shape,unit);
    ci.m_startWorldTransform.setIdentity();
    ci.m_startWorldTransform.setOrigin(p);
    return ci;
}

struct Rig {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape shape{.0625f};
    btRigidBody a{init(&shape,zero)},b{init(&shape,ab)},c{init(&shape,ac)};
    btRigidBody* bodies[3]={&a,&b,&c};
    btJointFeedback feedback{};
    btFixedConstraint native{a,b,local(ab),local(-ab)};
    btPhysXFixedConstraint substitute{a,b,local(ab),local(-ab)};
    btPhysXFixedConstraint right{a,c,local(ac),local(-ac)};
    btDistanceConstraint tie{b,c,zero,zero};
    World world{&dispatcher,&broad,&config};
    Joint motor;

    Rig() {
        world.setGravity(zero);
        world.setTgsIterations(8,2);
        world.setTgsNativeFloatArithmetic(false);
        world.getSolverInfo().m_numIterations=10;
        world.getSolverInfo().m_solverMode&=~SOLVER_RANDMIZE_ORDER;
        for (auto* body:bodies) {
            body->setActivationState(DISABLE_DEACTIVATION);
            body->setFlags(0);
            world.addRigidBody(body,1,0);
        }
        native.enableFeedback(true);
        native.setJointFeedback(&feedback);
        btDistanceConstraintParameters p;
        p.m_flags=BT_DISTANCE_MAX_ENABLED|BT_DISTANCE_SPRING_ENABLED;
        p.m_maxDistance=.9375f;
        p.m_tolerance=0;
        p.m_stiffness=24;
        p.m_damping=1;
        CHECK(tie.setParameters(p).isOk());
    }
    ~Rig() {
        if (motor.alive()) motor.destroy();
        for (int i=world.getNumConstraints()-1;i>=0;--i) world.removeConstraint(world.getConstraint(i));
        for (auto* body:bodies) world.removeRigidBody(body);
    }
};

float sign(unsigned period) { return (frame/period)%2 ? -1.f : 1.f; }
void target(Parameters& p) {
    auto q=identityPose();
    q.p.x=.078125f*sign(512);
    q.q.x=.0625f*sign(512);
    q.q.w=std::sqrt(1.f-q.q.x*q.q.x);
    CHECK(p.setTarget(q,{0,0,0},{0,0,0})==D6_OK);
}

struct History {
    std::array<JointInfo,capacity> past;
    std::vector<ImpulseSample> samples;
    void record(Joint& motor,const JointInfo& info) {
        past[frame%capacity]=info;
        if (frame%capacity!=capacity-1 && frame%block && frame+1<count) return;
        CHECK(motor.history(samples)==D6_OK && samples.size()==std::min(capacity,frame+1));
        unsigned index=frame+1-unsigned(samples.size());
        for (const auto& x:samples) {
            const auto& h=past[index%capacity];
            CHECK(x.sequence==index+1 && x.revision==h.revision && x.backend==h.backend);
            CHECK(x.dt==dt && !x.broken && x.forceB==h.forceB && x.torqueB==h.torqueB);
            CHECK(x.linearImpulseA==h.forceA*dt && x.linearImpulseB==h.forceB*dt);
            CHECK(x.angularImpulseA==h.torqueA*dt && x.angularImpulseB==h.torqueB*dt);
            CHECK(x.hostLinearImpulse==h.hostLinearImpulse && x.hostAngularImpulse==h.hostAngularImpulse);
            ++index;
        }
    }
};

// Every replay compares the full poses, velocities, and reactions at each
// physical step. Neither solver's private iteration buffers are required.
struct Sample {
    double x,twist;
    std::array<double,60> values;
};
struct Result {
    std::vector<Sample> trace;
    unsigned switches=0,pgs=0,tgs=0;
    double gap=0,angle=0,span=0,side=0,peakV=0,peakW=0,energy=0,balance=0;
    double force[4]={},torque[3]={};
};

double gap(const btTransform& a,const btTransform& b,const btVector3& arm) {
    return (a*local(arm).getOrigin()-b*local(-arm).getOrigin()).length();
}
double angle(const btQuaternion& q) {
    return 2*std::atan2(double(btVector3(q.x(),q.y(),q.z()).length()),std::abs(double(q.w())));
}
void measure(Rig& r,const JointInfo& info,bool pure,const btVector3* v0,
             const btVector3* applied,Result& out) {
    const auto& alt=r.substitute.getPhysXTgsFeedback();
    const auto& right=r.right.getPhysXTgsFeedback();
    const auto& tie=r.tie.getPhysXTgsFeedback();
    const btVector3 leftA=pure?alt.m_forceA:r.feedback.m_appliedForceBodyA;
    const btVector3 leftB=pure?alt.m_forceB:r.feedback.m_appliedForceBodyB;
    const btVector3 leftTorque=pure?alt.m_torqueB:r.feedback.m_appliedTorqueBodyB;
    const btVector3 force[]={info.forceB,leftB,right.m_forceB,tie.m_forceA};
    const btVector3 torque[]={info.torqueB,leftTorque,right.m_torqueB};
    const btVector3 net[]={info.forceB+leftA+right.m_forceA,
                           leftB+tie.m_forceA,right.m_forceB+tie.m_forceB};
    bounded((leftA+leftB).length(),.0005,"AB action/reaction");
    bounded((right.m_forceA+right.m_forceB).length(),.0005,"AC action/reaction");
    bounded((tie.m_forceA+tie.m_forceB).length(),.0005,"BC action/reaction");
    CHECK(tie.m_forceA.x()>.1f);
    const auto& a=r.a.getCenterOfMassTransform();
    const auto& b=r.b.getCenterOfMassTransform();
    const auto& c=r.c.getCenterOfMassTransform();
    const auto qa=a.getRotation();
    Sample sample{};
    sample.x=a.getOrigin().x();
    sample.twist=2*std::atan2(double(qa.x()),double(qa.w()));
    const auto peak=[](double& maximum,double value,double bound,const char* label) {
        bounded(value,bound,label);
        maximum=std::max(maximum,value);
    };
    peak(out.gap,std::max(gap(a,b,ab),gap(a,c,ac)),.008,"weld gap");
    peak(out.angle,std::max(angle(qa.inverse()*b.getRotation()),angle(qa.inverse()*c.getRotation())),
         .02,"weld angular error");
    peak(out.span,std::abs(double((b.getOrigin()-c.getOrigin()).length())-1),.01,"BC span drift");
    peak(out.side,a.getOrigin().cross(X).length(),.01,"lateral drift");
    bounded(std::abs(sample.x),.35,"travel");
    bounded(std::abs(sample.twist),.5,"twist");
    if (frame%512==511) {
        CHECK(sign(512)*sample.x>.02 && sign(512)*sample.twist>.04);
    }
    unsigned n=0;
    const auto save=[&](const btVector3& v) {
        for (int axis=0;axis<3;++axis) sample.values[n++]=v[axis];
    };
    double ke=0;
    for (int i=0;i<3;++i) {
        const auto& body=*r.bodies[i];
        const auto& v=body.getLinearVelocity();
        const auto& w=body.getAngularVelocity();
        const auto q=body.getCenterOfMassRotation();
        bounded(std::abs(double(q.length2())-1),2e-5,"quaternion norm");
        peak(out.peakV,v.length(),4,"speed");
        peak(out.peakW,w.length(),5,"angular speed");
        // All masses and principal inertias are one. Compare each body,
        // since a whole-rig sum alone would hide missing internal reactions.
        peak(out.balance,(v-v0[i]-(applied[i]+net[i])*dt).length(),.0002,"linear impulse closure");
        ke+=.5*double(v.length2()+w.length2());
        save(body.getCenterOfMassPosition());
        for (int j=0;j<4;++j) sample.values[n++]=q[j];
        save(v); save(w);
        CHECK(body.getTotalForce()==zero && body.getTotalTorque()==zero);
    }
    peak(out.energy,ke,24,"kinetic energy");
    for (int i=0;i<4;++i) {
        save(force[i]);
        out.force[i]+=dt*std::abs(double(force[i].x()));
        if (i<3) {
            save(torque[i]);
            out.torque[i]+=dt*std::abs(double(torque[i].x()));
        }
    }
    CHECK(n==sample.values.size());
    for (double x:sample.values) CHECK(std::isfinite(x));
    out.trace.push_back(sample);
}

Result run(const Session& session,bool pure,bool typed) {
    frame=0;
    Rig r;
    auto& w=r.world;
    Parameters p;
    CHECK(Parameters::defaults(session,p)==D6_OK);
    for (auto axis:{Axis::Y,Axis::Z,Axis::Swing1,Axis::Swing2})
        CHECK(p.setMotion(axis,Motion::Locked)==D6_OK);
    p.useForceLimits(true);
    CHECK(p.setAngularMode(D6_SWING_TWIST)==D6_OK);
    CHECK(p.setDrive(Drive::X,{256,48,64,0,1})==D6_OK);
    CHECK(p.setDrive(Drive::Twist,{192,48,64,0,1})==D6_OK);
    target(p);
    Backend route=pure?Backend::TGS:Backend::PGS;
    auto& motor=r.motor;
    CHECK((typed?motor.createReferenced(session,w,701,nullptr,&r.a,p,route):
                 motor.create(session,w,701,nullptr,&r.a,p,route))==D6_OK);
    CHECK(motor.setHistoryCapacity(capacity)==D6_OK);
    CHECK((pure?addPhysXTGS(w,r.substitute,true):addBulletPGS(w,r.native,true))==D6_OK);
    CHECK(addPhysXTGS(w,r.right,true)==D6_OK && addPhysXTGS(w,r.tie,true)==D6_OK);
    JointInfo info;
    CHECK(motor.info(info)==D6_OK && !info.prepareCalls);
    auto revision=info.revision;
    History history;
    Result result;
    result.trace.reserve(count);
    for (frame=0;frame<count;++frame) {
        if (frame && !pure && frame%block==0) {
            route=route==Backend::PGS?Backend::TGS:Backend::PGS;
            CHECK(motor.setBackend(route)==D6_OK);
            ++revision; ++result.switches;
        }
        if (frame && frame%512==0) {
            target(p);
            CHECK(motor.update(p)==D6_OK);
            ++revision;
            CHECK(w.stepSimulation(0,1,dt)==0 && motor.info(info)==D6_OK);
            CHECK(info.prepareCalls==frame && info.completed==frame && !info.feedbackValid);
        }
        const btVector3 applied[]={X*(.5f*sign(150)),X*(2.f*sign(97)),X*(-3.f*sign(131))};
        const float moment[]={.25f*sign(117),1.25f*sign(103),-.875f*sign(83)};
        btVector3 v0[3];
        for (int i=0;i<3;++i) {
            v0[i]=r.bodies[i]->getLinearVelocity();
            r.bodies[i]->applyCentralForce(applied[i]);
            r.bodies[i]->applyTorque(X*moment[i]);
        }
        CHECK(w.stepSimulation(dt,1,dt)==1 && w.getTgsStatus().isOk() && w.lastStatus()==D6_OK);
        CHECK(w.getNumConstraints()==4 && !r.dispatcher.getNumManifolds());
        const int si=pure?0:route==Backend::PGS?12:6;
        CHECK(w.getBulletPreparedJointRowCount()==si && w.getTgsPreparedRowCount()==19-si);
        CHECK(w.getInterleavedIterationCount()==(pure?0:10));
        CHECK(motor.info(info)==D6_OK && !info.broken && info.feedbackValid && info.lastStatus==D6_OK);
        CHECK(info.prepareCalls==frame+1 && info.completed==frame+1 && info.revision==revision);
        CHECK(info.backend==route && info.id==701);
        if (route==Backend::TGS) ++result.tgs; else ++result.pgs;
        history.record(motor,info);
        measure(r,info,pure,v0,applied,result);
    }
    CHECK(result.switches==(pure?0u:9u) && result.pgs==(pure?0u:count/2));
    for (double f:result.force) CHECK(f>4);
    for (double t:result.torque) CHECK(t>2);
    CHECK(motor.destroy()==D6_OK);
    return result;
}

Result replay(const Session& s,const char* name,bool pure,bool typed) {
    scenario=name;
    Result a=run(s,pure,typed);
    const Result b=run(s,pure,typed);
    for (frame=0;frame<count;++frame) CHECK(a.trace[frame].values==b.trace[frame].values);
    std::printf("endurance %s steps=%u repeats=2 pgs=%u tgs=%u switches=%u "
                "gap=%.9g angle=%.9g span=%.9g lateral=%.9g vmax=%.9g wmax=%.9g kinetic=%.9g "
                "impulse_error=%.9g abs_Jx_D6_AB_AC_BC=%.9g,%.9g,%.9g,%.9g "
                "abs_Lx_D6_AB_AC=%.9g,%.9g,%.9g replay=exact\n",name,count,a.pgs,a.tgs,
                a.switches,a.gap,a.angle,a.span,a.side,a.peakV,a.peakW,a.energy,a.balance,
                a.force[0],a.force[1],a.force[2],a.force[3],a.torque[0],a.torque[1],a.torque[2]);
    return a;
}

void compare(const Result& mixed,const Result& reference) {
    double x=0,twist=0;
    for (frame=0;frame<count;++frame) {
        const double dx=mixed.trace[frame].x-reference.trace[frame].x;
        const double dr=mixed.trace[frame].twist-reference.trace[frame].twist;
        x+=dx*dx;
        twist+=dr*dr;
    }
    x=std::sqrt(x/count);
    twist=std::sqrt(twist/count);
    bounded(x,.02,"travel RMS vs all TGS");
    bounded(twist,.03,"twist RMS vs all TGS");
    std::printf("endurance_delta %s vs=all_tgs rms_x=%.9g rms_twist=%.9g\n",scenario,x,twist);
}
}

int main(int argc,char** argv) try {
    if (argc!=2) return 2;
    d6::Module module;
    d6::Session normal,advanced;
    CHECK(module.open(argv[1])==D6_OK);
    CHECK(module.acquire(normal)==D6_OK && module.acquireAdvanced(advanced)==D6_OK);
    const auto reference=replay(normal,"all_tgs",true,false);
    compare(replay(normal,"mixed_connector",false,false),reference);
    compare(replay(advanced,"mixed_referenced_advanced",false,true),reference);
    normal.reset(); advanced.reset();
    CHECK(module.close()==D6_OK);
    std::printf("ENDURANCE PASS groups=3 repeats=2 steps_per_run=%u physical_steps=%u "
                "dt=1/256 history=%u closed_loop=AB_AC_BC\n",count,6*count,capacity);
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"ENDURANCE FAIL group=%s step=%u %s\n",scenario,frame+1,e.what());
    return 1;
}
