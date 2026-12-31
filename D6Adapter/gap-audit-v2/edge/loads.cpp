// A11: identical build inputs. The worker and the host never share symbols.
#if defined(ORIGINAL22)
#include <d6x/original.h>
#else
#include <d6h/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#endif
#include <cstdio>
#include <cstring>
#include <cmath>
#include <stdexcept>
#include <string>
namespace {
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" " #x);}while(0)
#define OK(x) do{int rc_=(x);if(rc_)throw std::runtime_error(std::to_string(__LINE__)+" " #x " rc="+std::to_string(rc_));}while(0)
using H=D6XHandle;
D6XApiV2 api{};
H session;
FILE *rows,*states;
unsigned key;
#ifdef ORIGINAL22
D6XOriginalV2 o{};
#else
D6XHostV2 host{};
D6JHostV2 kernel{};
D6THostV2 phases{};
D6HHostV2 paired{};
btVector3 bt(D6Vec3 p){return btVector3(p.x,p.y,p.z);}
D6Vec3 vec(btVector3 p){return {float(p.x()),float(p.y()),float(p.z())};}
#endif
const D6Vec3 arms[]={{0,0,0},{0,.5,0},{0,0,-.25},{.5,-.25,1}};
const D6Vec3 centers[]={{.00390625,-.001953125,.0078125},{2,0,0}};
const D6Vec3 v0={.25,-.375,.125},w0={.5,.25,-.125};
const D6Vec3 inertia={1,2,4};
const int axis[]={2,0,1};
void setup(D6DescV1& d,int arm,int forceLimit){
    d.preprocessing=D6_PRE_LEGACY;d.frame[0].p=d.frame[1].p=arms[arm];
    d.axis[0].motion=d.axis[1].motion=D6_LOCKED;
    d.axis[2].motion=D6_FREE;d.axis[2].drive={16,4,2,0,1};
    d.axis[2].target_velocity=2;d.limits_are_forces=forceLimit;
}
void state(int id,D6Vec3 p,D6Vec3 v,D6Vec3 w){
    std::fprintf(states,"%u,%d",key,id);
    for(D6Vec3 x:{p,v,w})std::fprintf(states,",%.17g,%.17g,%.17g",x.x,x.y,x.z);
    std::fputc('\n',states);
}
void trial(float dt,int arm,int load,int bounded,int restart){
    const D6Vec3 force=(load&1)?D6Vec3{8,-16,4}:D6Vec3{};
    const D6Vec3 torque=(load&2)?D6Vec3{4,8,-16}:D6Vec3{};
    H w=0;
    auto record=[&](int k,double speed,double diag,double cfm,double rhs,double vrhs,double lo,double hi,double pi,double vi){
        std::fprintf(rows,"%u,%.17g,%d,%d,%d,%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
            key,dt,arm,load,bounded,restart,k,axis[k],speed,diag,cfm,rhs,vrhs,lo,hi,pi,vi);
    };
#ifdef ORIGINAL22
    D6OWorld cfg{};D6OBody body{};D6OJoint joint{};
    OK(o.defaults(&cfg,sizeof cfg,&body,sizeof body,&joint,sizeof joint));
    cfg.flags=restart?D6O_RESTART:0;cfg.gravity={};cfg.solver_mode=0;
    cfg.position_iterations=3;cfg.velocity_iterations=2;cfg.iterations=5;
    OK(o.create(session,&cfg,sizeof cfg,&w));
    for(int n=0;n<2;n++){
        body.id=n+1;body.mask=0;body.flags=D6O_NEVER_SLEEP;body.gyro=0;
        body.mass=2;body.inertia=inertia;body.pose.p=centers[n];body.linear=v0;body.angular=w0;
        OK(o.add_body(w,&body,sizeof body));
        D6OChange q{};q.version=D6X_ABI_V2;q.size=sizeof q;q.id=body.id;
        q.action=D6O_FORCE;q.linear=force;q.angular=torque;OK(o.change(w,&q,sizeof q));
    }
    joint.id=71;joint.bodies[1]=1;joint.options=D6O_SNAPSHOT|D6O_FEEDBACK;
    setup(joint.desc,arm,bounded);OK(o.add_joint(w,&joint,sizeof joint));
    D6OStep step{D6X_ABI_V2,sizeof step,dt,dt,0,0};D6OStats stats{};
    OK(o.step(w,&step,sizeof step,&stats,sizeof stats));
    CHECK(stats.completed==1 && !stats.contacts);
    D6OResult r{};OK(o.result(w,joint.id,&r,sizeof r));
    CHECK(r.rows_valid && r.count==3 && r.snapshot_valid && r.snapshot_dt==dt);
    for(int k=0;k<3;k++){
        CHECK(r.prepared[k].axis==axis[k] && r.origin[k]==k);
        const auto& a=r.diag[k];
        record(k,a.initial_speed,a.inverse_diagonal,a.cfm,a.position_rhs,a.velocity_rhs,a.lower,a.upper,a.position_impulse,a.velocity_impulse);
    }
    for(int n=0;n<2;n++){
        D6OState s{};OK(o.state(w,n+1,&s,sizeof s));
        state(n,s.pose.p,s.linear,s.angular);
    }
    OK(o.destroy(w));
#else
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape shape(.125f);
    btRigidBody body(2,nullptr,&shape,bt(inertia)),free(2,nullptr,&shape,bt(inertia));
    btRigidBody* bodies[]={&body,&free};
    d6x::World world(&dispatcher,&broad,&cfg);
    OK(world.bind(w));world.setGravity(btVector3(0,0,0));
    auto& si=world.getSolverInfo();si.m_numIterations=5;si.m_splitImpulse=false;
    si.m_solverMode=0;si.m_leastSquaresResidualThreshold=-1;
    H id=0,j=0;
    for(int n=0;n<2;n++){
        auto& b=*bodies[n];auto pose=btTransform::getIdentity();pose.setOrigin(bt(centers[n]));
        b.setCenterOfMassTransform(pose);b.setInterpolationWorldTransform(pose);
        b.setFlags(0);b.setActivationState(DISABLE_DEACTIVATION);
        b.setLinearVelocity(bt(v0));b.setAngularVelocity(bt(w0));world.addRigidBody(&b,1,0);
        b.applyCentralForce(bt(force));b.applyTorque(bt(torque));
    }
    OK(world.track(body,id));
    D6InputV1 defaults{};OK(api.defaults(session,&defaults,sizeof defaults));
    D6XJointV2 q{};q.version=D6X_ABI_V2;q.size=sizeof q;q.id=71;q.backend=D6X_PGS;
    q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();q.bodies[1]=id;
    q.desc=defaults.desc;setup(q.desc,arm,bounded);
    OK(kernel.create(session,w,&q,sizeof q,0,D6J_SOURCE32,&j));OK(kernel.capture(w,j,15));
    D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,dt};
    D6TOptionsV2 options{D6T_ABI_V2,sizeof options,3,2,restart?unsigned(D6T_RESTART):0u,0};
    OK(paired.step(w,&options,sizeof options,&tick,sizeof tick));
    D6TTraceV2 t{};OK(phases.read(w,j,&t,sizeof t));CHECK(t.count==3 && t.dt==dt && t.completed==1);
    D6HTraceV2 h{};OK(paired.read(w,j,&h,sizeof h));CHECK(h.body[1].mask==127);
    const auto& m=h.body[1].sample;
    for(int k=0;k<3;k++){
        D6JSampleV2 first{},last{};OK(kernel.read(w,j,k,&first,sizeof first));OK(kernel.read(w,j,k+9,&last,sizeof last));
        CHECK(first.total==15 && first.row==unsigned(k) && last.row==unsigned(k));
        const auto& x=first.input;const auto& a=t.rows[k];
        CHECK(x.rhs==a.position_rhs && last.input.rhs==a.velocity_rhs);
        CHECK(x.linear[1][axis[k]]==-1);
        double speed=0;
        for(int u=0;u<3;u++){
            speed+=x.linear[1][u]*(m[D6H_BASE][u]+m[D6H_LOAD][u]);
            speed+=x.angular[1][u]*(m[D6H_BASE][u+3]+m[D6H_LOAD][u+3]);
        }
        record(k,speed,x.inverse_diagonal,x.cfm,a.position_rhs,a.velocity_rhs,a.lower,a.upper,a.position_total,a.velocity_total);
    }
    for(int n=0;n<2;n++){
        auto& b=*bodies[n];
        state(n,vec(b.getCenterOfMassPosition()),vec(b.getLinearVelocity()),vec(b.getAngularVelocity()));
    }
    OK(host.destroy(w,j));OK(world.untrack(id));world.removeRigidBody(&body);world.removeRigidBody(&free);OK(world.unbind());
#endif
    ++key;
}
}
int main(int argc,char**argv)try{
    CHECK(argc==4);
    rows=std::fopen(argv[2],"wx");states=std::fopen(argv[3],"wx");CHECK(rows&&states);
    std::fprintf(rows,"id,dt,arm,load,force_limit,restart,k,axis,speed,inv,cfm,rhs,vrhs,lo,hi,pi,vi\n");
    std::fprintf(states,"id,body,x,y,z,vx,vy,vz,wx,wy,wz\n");
    H module=0;
#ifdef ORIGINAL22
    OK(d6x_query(D6X_ABI_V2,sizeof api,&api));
#else
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
#endif
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
#ifdef ORIGINAL22
    OK(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
#else
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof kernel,&kernel));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    OK(api.extension(session,D6H_EXT_HOST,D6H_ABI_V2,sizeof paired,&paired));
#endif
    for(float dt:{1.f/128,1.f/60,.01147f})for(int arm=0;arm<4;arm++)for(int load=0;load<4;load++)
        for(int bound=0;bound<2;bound++)for(int restart=0;restart<2;restart++)trial(dt,arm,load,bound,restart);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(rows)&&!std::fclose(rows));CHECK(!std::ferror(states)&&!std::fclose(states));
    std::printf("A11 %u scenes\n",key);return 0;
}catch(const std::exception& e){std::fprintf(stderr,"id=%u %s\n",key,e.what());return 1;}
