// Independent end-state checks. In particular, a row bias change alone
// cannot produce both the measured motion transform and the final velocity.
#include <d6t/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
namespace {
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) do{auto code_=(x);if(code_!=D6_OK)throw std::runtime_error(std::string(#x)+" code "+std::to_string(code_)+" line "+std::to_string(__LINE__));}while(0)
using H=D6XHandle;
D6XApiV2 api{};
D6XHostV2 host{};
D6KHostV2 k{};
D6RHostV2 r{};
D6THostV2 t{};
H session=0;
FILE* csv=nullptr;
unsigned rejected=0,samples=0;
const char* label="init";
const btVector3 zero(0,0,0),one(1,1,1);
const D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,1./128};
D6TOptionsV2 mode(unsigned p,unsigned v,bool restart){
    return {D6T_ABI_V2,sizeof(D6TOptionsV2),p,v,restart?unsigned(D6T_RESTART):0u,0};
}
struct Scene {
    btDefaultCollisionConfiguration conf;
    btCollisionDispatcher dispatcher{&conf};
    btDbvtBroadphase broad;
    btSphereShape shape{.1f};
    btRigidBody b{1,nullptr,&shape,one},a{1,nullptr,&shape,one},d{1,nullptr,&shape,one};
    btPoint2PointConstraint point{b,a,zero,zero};
    btPhysXFixedConstraint fixed{b,d,btTransform::getIdentity(),btTransform::getIdentity()};
    d6x::World sim{&dispatcher,&broad,&conf};
    H w=0,id=0,j[2]{};
    D6XJointV2 q{};
    explicit Scene(bool pair=false){
        OK(sim.bind(w));sim.setGravity(zero);sim.setTgsIterations(2,1);
        auto& si=sim.getSolverInfo();
        si.m_numIterations=3;si.m_splitImpulse=false;si.m_solverMode=0;
        si.m_leastSquaresResidualThreshold=-1;
        btTransform initial=btTransform::getIdentity();
        initial.setOrigin(btVector3(.03f,.02f,0));
        b.setCenterOfMassTransform(initial);b.setInterpolationWorldTransform(initial);
        b.setActivationState(DISABLE_DEACTIVATION);b.setFlags(0);
        sim.addRigidBody(&b,1,0);OK(sim.track(b,id));
        D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
        q.version=D6X_ABI_V2;q.size=sizeof q;q.id=21;q.backend=D6X_PGS;
        q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
        q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();q.bodies[1]=id;
        q.desc=input.desc;q.desc.axis[0].motion=D6_LOCKED;
        OK(k.create(session,w,&q,sizeof q,0,&j[0]));
        if(pair){
            // Two independent, non-orthogonal locks, as in the original
            // PGSVelocityRestartTest::policy finite-budget experiment.
            auto rotated=q;++rotated.id;
            rotated.desc.frame[0].q=rotated.desc.frame[1].q={0,0,std::sin(.4f),std::cos(.4f)};
            OK(k.create(session,w,&rotated,sizeof rotated,0,&j[1]));
        }
    }
    void close(){
        if(j[1])OK(host.destroy(w,j[1]));
        OK(host.destroy(w,j[0]));OK(sim.untrack(id));
        sim.removeRigidBody(&b);OK(sim.unbind());
    }
    void run(const char* test,const D6TOptionsV2& o,D6TTraceV2& tr,const D6XStepV2& step=tick){
        label=test;
        auto& si=sim.getSolverInfo();
        si.m_numIterations=int(o.position_iterations+o.velocity_iterations);
        const auto x=b.getCenterOfMassPosition();
        OK(t.step(w,&o,sizeof o,&step,sizeof step));
        OK(t.read(w,j[0],&tr,sizeof tr));
        CHECK(tr.count==1 && tr.flags==o.flags && tr.integrated==2);
        CHECK(tr.dt==step.dt);
        CHECK(tr.position_iterations==o.position_iterations && tr.velocity_iterations==o.velocity_iterations);
        CHECK(!tr.position_seed_rows && !tr.velocity_seed_rows);
        const auto& v=tr.rows[0];
        const auto actual=b.getCenterOfMassPosition();
        std::fprintf(csv,"%s,%u,%u,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
            test,tr.position_iterations,tr.velocity_iterations,tr.flags,step.substeps,step.dt,
            v.position_initial,v.position_total,v.velocity_initial,v.velocity_total,v.position_rhs,
            v.velocity_rhs,tr.position_linear[1][0],tr.final_linear[1][0],double(actual.x()),double(actual.y()));
        std::fflush(csv);++samples;
        CHECK(v.position_initial==0);
        CHECK(v.velocity_initial==((o.flags&D6T_RESTART)?0:v.position_total));
        for(int i=0;i<3;++i){
            CHECK(std::abs(b.getLinearVelocity()[i]-tr.final_linear[1][i])<1e-6);
            CHECK(std::abs(b.getAngularVelocity()[i]-tr.final_angular[1][i])<1e-6);
            if(step.substeps==1)CHECK(std::abs(actual[i]-x[i]-step.dt*tr.position_linear[1][i])<1e-6);
        }
        D6RTraceV2 record{};OK(r.read(w,j[0],&record,sizeof record));
        CHECK(record.count==1 && record.rows[0].position_calls==tr.position_iterations &&
              record.rows[0].velocity_calls==tr.velocity_iterations && record.rows[0].total==v.velocity_total);
    }
    void refuse(const char* name,const D6TOptionsV2& o,const D6XStepV2& s=tick){
        label=name;
        const auto pose=b.getCenterOfMassTransform();
        const auto v=b.getLinearVelocity(),spin=b.getAngularVelocity();
        const auto rc=t.step(w,&o,sizeof o,&s,sizeof s);
        CHECK(rc!=D6_OK && pose==b.getCenterOfMassTransform());
        CHECK(v==b.getLinearVelocity() && spin==b.getAngularVelocity());
        ++rejected;
    }
};
void oblique(){
    for(unsigned n:{1u,100u}){
        Scene carry(true),restart(true);
        // A large ordinary SI convergence threshold must never suppress
        // requested position or velocity iterations in the strict path.
        carry.sim.getSolverInfo().m_leastSquaresResidualThreshold=1e8f;
        restart.sim.getSolverInfo().m_leastSquaresResidualThreshold=1e8f;
        D6TTraceV2 x{},y{};
        carry.run("oblique-carry",mode(4,n,false),x);
        restart.run("oblique-restart",mode(4,n,true),y);
        CHECK(carry.b.getCenterOfMassTransform()==restart.b.getCenterOfMassTransform());
        CHECK((restart.b.getCenterOfMassPosition()-btVector3(.03f,.02f,0)).length()>.001f);
        CHECK(restart.b.getLinearVelocity().isZero());
        if(n==1)CHECK(carry.b.getLinearVelocity().length()>1e-3);
        else CHECK(carry.b.getLinearVelocity().length()<1e-5);
        for(int i=0;i<2;++i){
            OK(t.read(carry.w,carry.j[i],&x,sizeof x));OK(t.read(restart.w,restart.j[i],&y,sizeof y));
            CHECK(x.rows[0].position_total==y.rows[0].position_total);
            CHECK(x.rows[0].velocity_initial==x.rows[0].position_total);
            CHECK(y.rows[0].velocity_initial==0 && y.rows[0].velocity_total==0);
        }
        carry.close();restart.close();
    }
}
void small(){
    // Cancellation check. The free force impulse is far below an FP32
    // ulp of the position correction. Resetting by subtraction loses it.
    const btScalar f=btScalar(1./1048576);
    for(double dt:{1./64,1./256}){
        Scene scene;
        auto step=tick;step.dt=dt;
        scene.b.applyCentralForce(btVector3(f,-2*f,0));
        scene.b.applyTorque(btVector3(0,0,4*f));
        D6TTraceV2 tr{};
        scene.run("tiny-load",mode(2,1,true),tr,step);
        const auto& row=tr.rows[0];
        CHECK(std::abs(row.position_total)>.01 && std::abs(row.velocity_total)==dt*f);
        CHECK(scene.b.getLinearVelocity().x()==0 && scene.b.getLinearVelocity().y()==-2*f*dt);
        CHECK(scene.b.getAngularVelocity().z()==4*f*dt);
        D6XJointInfoV2 info{};OK(host.info(scene.w,scene.j[0],&info,sizeof info));
        CHECK(info.feedback_valid && std::abs(info.force[1][0])==f);
        scene.close();
    }
}
void consecutive(){
    Scene a,b;
    for(Scene* x:{&a,&b})x->b.setLinearVelocity(btVector3(0,.125f,.25f));
    for(bool restart:{true,false,true}){
        auto s=tick;s.substeps=3;s.dt=restart?1./128:1./64;
        auto policy=mode(2,1,restart);
        D6TTraceV2 tr{};
        a.run("three",policy,tr,s);
        s.substeps=1;
        for(int i=0;i<3;++i)b.run("separate",policy,tr,s);
        CHECK(a.b.getCenterOfMassTransform()==b.b.getCenterOfMassTransform());
        CHECK(a.b.getLinearVelocity()==b.b.getLinearVelocity());
    }
    D6XJointInfoV2 info{};OK(host.info(a.w,a.j[0],&info,sizeof info));CHECK(info.completed==9);
    a.close();b.close();
}
void guards(){
    Scene s;
    const auto o=mode(2,1,true);
    s.refuse("no-position",mode(0,1,true));s.refuse("no-velocity",mode(1,0,true));
    auto invalid=o;invalid.flags=0x80000000u;s.refuse("flags",invalid);
    invalid=o;invalid.version=0;s.refuse("version",invalid);
    invalid=o;--invalid.size;s.refuse("short",invalid);
    auto bad=tick;bad.substeps=0;s.refuse("no-step",o,bad);
    for(double dt:{0.,-1.,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}){
        bad=tick;bad.dt=dt;s.refuse("dt",o,bad);
    }
    auto& si=s.sim.getSolverInfo();
    si.m_splitImpulse=true;s.refuse("split",o);si.m_splitImpulse=false;
    si.m_solverMode=SOLVER_USE_WARMSTARTING;s.refuse("solver-warm",o);
    si.m_solverMode=SOLVER_RANDMIZE_ORDER;s.refuse("random",o);si.m_solverMode=0;
    auto* typed=s.sim.getConstraint(0);
    typed->setOverrideNumSolverIterations(9);s.refuse("override",o);
    typed->setOverrideNumSolverIterations(-1);
    auto changed=s.q;changed.desc.mass_scale.linear1=.5f;
    OK(host.update(s.w,s.j[0],&changed,sizeof changed));s.refuse("scale-restart",o);
    OK(host.update(s.w,s.j[0],&s.q,sizeof s.q));
    for(auto* body:{&s.a,&s.d}){
        body->setFlags(0);body->setActivationState(DISABLE_DEACTIVATION);
        s.sim.addRigidBody(body,1,0);
    }
    OK(d6::addBulletPGS(s.sim,s.point,true));s.refuse("native",o);
    OK(d6::addPhysXTGS(s.sim,s.fixed,true));s.refuse("interleaved",o);
    // Explicit fallback by the caller. The old mixed entry must still run.
    label="ordinary-3A";
    s.b.setLinearVelocity(btVector3(0,.25f,.125f));
    D6KTraceV2 m{};OK(k.step(s.w,&tick,sizeof tick,s.j,1,&m,sizeof m,1));
    CHECK(m.map.interleaved && m.map.backend==D6X_PGS && m.map.iterations==3);
    CHECK(m.map.input.phases==(D6P_POSITION|D6P_VELOCITY));
    CHECK(s.a.getLinearVelocity().length2()>0 && s.d.getLinearVelocity().length2()>0);
    s.sim.removeConstraint(&s.point);s.refuse("tgs",o);
    s.sim.removeConstraint(&s.fixed);
    s.sim.removeRigidBody(&s.a);s.sim.removeRigidBody(&s.d);
    D6TTraceV2 tr{};s.run("after-guards",o,tr);
    s.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"case,position_iterations,velocity_iterations,flags,substeps,dt,position_initial,position_total,velocity_initial,velocity_total,position_rhs,velocity_rhs,motion_x,final_x,x,y\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof t,&t));
    oblique();small();consecutive();guards();
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(csv) && !std::fclose(csv));
    std::printf("TRANSITION PASS samples=%u rejected=%u oblique=4 tiny=2 mixed=1\n",samples,rejected);
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"transition %s: %s\n",label,e.what());return 1;}
