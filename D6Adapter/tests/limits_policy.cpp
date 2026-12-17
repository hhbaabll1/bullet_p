#include <d6adapter/checkpoint.hpp>
#include <btBulletDynamicsCommon.h>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <unistd.h>

namespace {
using namespace d6;
#define REQUIRE(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#x); } } while (0)
const btScalar h=btScalar(1)/128;
const btVector3 zero(0,0,0),X(1,0,0);
struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape sphere{.1f};
    btRigidBody b{1,nullptr,&sphere,btVector3(1,1,1)};
    World w{&dispatcher,&broad,&config};
    Joint motor;
    Scene() {
        REQUIRE(w.enablePgsCache()==D6_OK);
        w.setGravity(zero);
        b.setActivationState(DISABLE_DEACTIVATION);
        w.addRigidBody(&b,1,0);
        w.setTgsIterations(4,1);
        w.getSolverInfo().m_numIterations=12;
        w.getSolverInfo().m_solverMode|=SOLVER_USE_WARMSTARTING;
    }
    D6Status attach(const Session& session,Parameters p,bool typed,Backend mode) {
        return typed?motor.createReferenced(session,w,21,nullptr,&b,p,mode):
                     motor.create(session,w,21,nullptr,&b,p,mode);
    }
    void step(btScalar dt=h) {
        REQUIRE(w.stepSimulation(dt,1,dt)==1 && w.lastStatus()==D6_OK && w.getTgsStatus().isOk());
    }
    ~Scene() { if (motor.alive()) motor.destroy(); w.removeRigidBody(&b); }
};

void scaled(const Session& session) {
    Scene s;
    Parameters p;
    REQUIRE(Parameters::defaults(session,p)==D6_OK);
    REQUIRE(p.setMotion(Axis::Twist,Motion::Locked)==D6_OK);
    const float tiny=std::ldexp(1.f,-24);
    REQUIRE(p.setMassScale({1,1,1,tiny})==D6_OK);
    REQUIRE(s.attach(session,p,true,Backend::PGS)==D6_UNSUPPORTED);
    p.desc.allow_small_scaled_response=1;
    REQUIRE(s.attach(session,p,false,Backend::PGS)==D6_UNSUPPORTED);
    REQUIRE(s.attach(session,p,true,Backend::TGS)==D6_UNSUPPORTED);
    REQUIRE(s.attach(session,p,true,Backend::PGS)==D6_OK);
    REQUIRE(s.motor.setBackend(Backend::TGS)==D6_UNSUPPORTED);
    s.b.setAngularVelocity(X);
    s.step();
    D6PolicyPlanV1 plan;
    REQUIRE(s.motor.lastPlan(plan)==D6_OK && plan.active.count==1);
    const float arm=plan.active.rows[0].angular1.x;
    REQUIRE(arm!=0 && plan.classification[0]==D6_RESPONSE_TINY && plan.response[0]==tiny*arm*arm);
    REQUIRE(btFabs(s.b.getAngularVelocity().x())<1e-5);
    D6CacheV1 cache;
    REQUIRE(s.motor.lastImpulseCache(cache)==D6_OK);
    REQUIRE(std::abs(std::abs(cache.velocity[0]*arm)*tiny-1)<1e-5);
    p.desc.mass_scale.angular1=0;
    REQUIRE(s.motor.update(p)==D6_SOURCE_REJECTED);
    p.desc.mass_scale.angular1=std::numeric_limits<float>::denorm_min();
    REQUIRE(s.motor.update(p)!=D6_OK);
    p.desc.mass_scale.angular1=1;
    p.desc.allow_pair_reduction=1;
    REQUIRE(s.motor.update(p)==D6_UNSUPPORTED);
}

void spring(const Session& session,bool typed,Backend backend,bool allow) {
    Scene s;
    Parameters p;
    REQUIRE(Parameters::defaults(session,p)==D6_OK);
    const float damping=std::ldexp(1.f,-18);
    REQUIRE(p.setDrive(Drive::X,{0,damping,32,0,1})==D6_OK);
    REQUIRE(p.setTarget(identityPose(),{4,0,0},{0,0,0})==D6_OK);
    p.desc.allow_small_spring=allow;
    REQUIRE(s.attach(session,p,typed,backend)==D6_OK);
    D6PolicyPlanV1 plan;
    if (!allow) {
        REQUIRE(s.w.stepSimulation(h,1,h)<0);
        REQUIRE(s.w.lastStatus()!=D6_OK && s.b.getLinearVelocity().isZero());
        REQUIRE(s.motor.lastPlan(plan)!=D6_OK);
        D6CacheV1 cache;
        REQUIRE(s.motor.lastImpulseCache(cache)==D6_NO_SAMPLE);
        return;
    }
    s.step();
    REQUIRE(s.motor.lastPlan(plan)==D6_OK && plan.active.count==1);
    D6CoefficientsV1 c;
    const auto op=session.policy()->coefficients;
    const auto& row=plan.active.rows[0];
    REQUIRE(op(&row,h,1,0,1,&c)==D6_OK && c.small && c.inverse_diagonal>0);
    REQUIRE(op(&row,h,1,0,0,&c)==D6_SOURCE_REJECTED);
    REQUIRE(std::isfinite(s.b.getLinearVelocity().x()) && s.b.getLinearVelocity().x()>0);
    REQUIRE(btFabs(s.b.getLinearVelocity().x()-4*h*damping)<btScalar(1e-10));
}

void guards(const Session& session,const char* prefix) {
    Scene s;
    Parameters p;
    REQUIRE(Parameters::defaults(session,p)==D6_OK);
    p.desc.preprocessing=D6_PRE_ORTHOGONAL;
    p.desc.omit_zero_equalities=1;
    REQUIRE(p.setDrive(Drive::X,{0,128,16,0,1})==D6_OK);
    p.useForceLimits(true);
    REQUIRE(p.setTarget(identityPose(),{8,0,0},{0,0,0})==D6_OK);
    REQUIRE(s.attach(session,p,true,Backend::PGS)==D6_OK);
    s.step(); s.step();
    CacheInfo v;
    REQUIRE(s.motor.cacheInfo(v)==D6_OK && v.captured==1 && v.seeded==1);
    s.step(h/2);
    REQUIRE(s.motor.cacheInfo(v)==D6_OK && !v.seeded && v.admission==D6_REUSE_TIME_STEP_CHANGED);
    s.b.setCenterOfMassPose(X,btQuaternion::getIdentity());
    s.step(h/2);
    REQUIRE(s.motor.cacheInfo(v)==D6_OK && !v.seeded && v.admission==D6_REUSE_EXTERNAL_POSE_CHANGED);
    s.w.getSolverInfo().m_solverMode&=~SOLVER_USE_WARMSTARTING;
    s.step(h/2);
    REQUIRE(s.motor.cacheInfo(v)==D6_OK && !v.seeded);
    std::string path=std::string(prefix)+".XXXXXX";
    int fd=mkstemp(&path[0]);
    REQUIRE(fd>=0 && !close(fd));
    REQUIRE(Checkpoint::save(path.c_str(),s.w,{{9,&s.b}})==D6_OK);
    Scene target;
    Checkpoint restore;
    REQUIRE(restore.restore(path.c_str(),session,target.w,{{9,&target.b}})==D6_OK);
    auto* motor=restore.find(21);
    D6CacheV1 old;
    REQUIRE(motor && motor->lastImpulseCache(old)==D6_NO_SAMPLE);
    target.step(h/2);
    REQUIRE(motor->cacheInfo(v)==D6_OK && v.captured==1 && !v.seeded);
    REQUIRE(motor->lastImpulseCache(old)==D6_OK && old.plan.mode==D6_PRE_ORTHOGONAL);
    REQUIRE(restore.clear()==D6_OK && !target.w.getNumConstraints());
}
}
int main(int argc,char** argv) try {
    REQUIRE(argc==3);
    d6::Module module;
    d6::Session session;
    REQUIRE(module.open(argv[1])==D6_OK && module.acquireAdvanced(session)==D6_OK);
    scaled(session);
    for (bool typed:{false,true}) for (auto b:{Backend::PGS,Backend::TGS})
        for (bool allow:{true,false}) spring(session,typed,b,allow);
    guards(session,argv[2]);
    session.reset();
    REQUIRE(module.close()==D6_OK);
    std::puts("LIMITS PASS scaled=1 springs=8 dt=1 teleport=1 restore=1");
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); return 1; }
