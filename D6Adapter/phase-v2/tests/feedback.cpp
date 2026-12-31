// Two-phase feedback is the final velocity-stage wrench. Position impulses
// determine the motion used for integration, even with velocity restart.
#include <d6t/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

namespace {
using H=D6XHandle;
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) do{auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::string(#x)+" code "+std::to_string(rc_)+" line "+std::to_string(__LINE__));}while(0)
D6XApiV2 api{};
D6XHostV2 h{};
D6KHostV2 k{};
D6CHostV2 c{};
D6THostV2 t{};
H session=0;
FILE* out=nullptr;
const char* label="setup";
unsigned samples=0,breaks=0;
const btVector3 zero(0,0,0);
bool near(double a,double b){return std::isfinite(a)&&std::abs(a-b)<=2.e-6*(1+std::abs(b));}
btVector3 vec(D6Vec3 v){return {v.x,v.y,v.z};}

struct Scene {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    btSphereShape sphere{.125f};
    btRigidBody body{1,nullptr,&sphere,btVector3(1,1,1)};
    d6x::World sim{&dispatcher,&broad,&cfg};
    H w=0,j=0,a=0;
    D6XJointV2 desc{};
    D6TTraceV2 tr{};
    D6XJointInfoV2 info{};
    D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,1./128};
    D6TOptionsV2 o{D6T_ABI_V2,sizeof o,4,2,0,0};
    Scene(const char* name,unsigned flags,double dt){
        label=name;tick.dt=dt;o.flags=flags;
        OK(sim.bind(w));sim.setGravity(zero);
        auto& si=sim.getSolverInfo();
        si.m_solverMode=0;si.m_splitImpulse=false;si.m_numIterations=6;
        body.setFlags(0);body.setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(&body,1,0);OK(sim.track(body,a));
        D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
        desc.version=D6X_ABI_V2;desc.size=sizeof desc;desc.id=13;desc.backend=D6X_PGS;
        desc.bodies[0]=a;desc.frame_space[0]=D6X_FRAME_COM;desc.frame_space[1]=D6X_FRAME_WORLD;
        desc.actor_in_com[0]=desc.actor_in_com[1]=d6::identityPose();
        desc.desc=input.desc;desc.desc.preprocessing=D6_PRE_LEGACY;
    }
    ~Scene(){
        if(j)h.destroy(w,j);
        if(a)sim.untrack(a);
        if(body.isInWorld())sim.removeRigidBody(&body);
        if(w)sim.unbind();
    }
    void create(double f=1e6,double torque=1e6){
        OK(k.create(session,w,&desc,sizeof desc,0,&j));
        OK(h.thresholds(w,j,f,torque));
        D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,D6C_CACHE|D6C_SNAPSHOT,0};
        OK(c.configure(w,j,&opt,sizeof opt));
        empty();
    }
    void empty(){
        D6CSnapshotV2 snap{};D6CReportV2 report{};D6TTraceV2 trace{};
        CHECK(t.read(w,j,&trace,sizeof trace)==D6X_NO_SAMPLE);
        CHECK(c.report(w,j,&report,sizeof report)==D6X_NO_SAMPLE);
        CHECK(c.snapshot(w,j,&snap,sizeof snap)==D6X_NO_SAMPLE);
    }
    void solve(bool broken=false){
        OK(t.step(w,&o,sizeof o,&tick,sizeof tick));
        OK(t.read(w,j,&tr,sizeof tr));OK(h.info(w,j,&info,sizeof info));
        CHECK(tr.count>0 && tr.count<=D6PREP_MAX_ROWS);
        CHECK(tr.position_iterations==4 && tr.velocity_iterations==2 && tr.integrated==1);
        CHECK(!tr.position_seed_rows && !tr.velocity_seed_rows);
        const auto& row=tr.rows[0];
        std::fprintf(out,"%s,%u,%.17g,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%u,%u\n",
            label,o.flags,tick.dt,tr.count,row.position_total,row.velocity_initial,row.velocity_total,
            tr.position_linear[0][0],tr.final_linear[0][0],tr.linear_impulse[0],tr.linear_impulse[1],
            tr.angular_impulse[0],tr.angular_impulse[2],info.torque[0][2],tr.broken,info.feedback_valid);
        CHECK(bool(tr.broken)==broken && bool(info.broken)==broken);
        ++samples;
        for(unsigned i=0;i<tr.count;++i){
            const auto& r=tr.rows[i];
            CHECK(r.position_initial==0 && r.velocity_initial==((o.flags&D6T_RESTART)?0:r.position_total));
        }
        D6CSnapshotV2 snap{};
        if(broken){
            ++breaks;
            CHECK(!info.enabled && !info.feedback_valid);
            CHECK(c.snapshot(w,j,&snap,sizeof snap)==D6X_NO_SAMPLE);
            D6CReportV2 report{};CHECK(c.report(w,j,&report,sizeof report)==D6X_NO_SAMPLE);
            D6TTraceV2 again{};OK(t.read(w,j,&again,sizeof again));
            CHECK(again.broken && again.rows[0].velocity_total==row.velocity_total);
            return;
        }
        CHECK(info.enabled && info.feedback_valid);
        OK(c.snapshot(w,j,&snap,sizeof snap));
        CHECK(snap.map.phases==(D6P_POSITION|D6P_VELOCITY) && snap.plan.active.count==tr.count);
        btVector3 p=zero,l=zero;
        for(unsigned i=0;i<tr.count;++i){
            const auto& v=snap.plan.active.rows[i];
            CHECK(near(snap.map.active[1][i],tr.rows[i].position_total));
            CHECK(near(snap.map.active[2][i],tr.rows[i].velocity_total));
            if(v.flags&D6_OUTPUT_FORCE){
                p+=vec(v.linear0)*btScalar(tr.rows[i].velocity_total);
                l+=vec(v.angular0)*btScalar(tr.rows[i].velocity_total);
            }
        }
        const auto anchor=l-vec(snap.plan.source.body0_world_offset).cross(p);
        for(int i=0;i<3;++i){
            CHECK(near(tr.linear_impulse[i],p[i]) && near(tr.angular_impulse[i],anchor[i]));
            CHECK(near(info.force[0][i]*tick.dt,p[i]) && near(info.torque[0][i]*tick.dt,l[i]));
            CHECK(near(tr.final_linear[0][i],body.getLinearVelocity()[i]));
            CHECK(near(tr.final_angular[0][i],body.getAngularVelocity()[i]));
        }
    }
};
void bias(unsigned flags,double dt){
    Scene s("bias",flags,dt);
    btTransform pose=btTransform::getIdentity();pose.getOrigin().setX(.0625f);
    s.body.setCenterOfMassTransform(pose);s.body.setInterpolationWorldTransform(pose);
    s.desc.desc.axis[0].motion=D6_LOCKED;
    s.create(.01,.01);s.solve();
    const auto& r=s.tr.rows[0];
    CHECK(std::abs(r.position_total)>.01 && near(r.velocity_total,0));
    CHECK(near(s.tr.linear_impulse[0],0) && near(s.tr.final_linear[0][0],0));
    CHECK(std::abs(s.tr.position_linear[0][0])>.01);
    CHECK(near(s.body.getCenterOfMassPosition().x(),.0625+dt*s.tr.position_linear[0][0]));
}
void offset(unsigned flags,double dt){
    Scene s("offset",flags,dt);
    auto& d=s.desc.desc;d.axis[0].motion=D6_LOCKED;
    d.frame[0].p.y=d.frame[1].p.y=.5f;
    s.body.setLinearVelocity(btVector3(.25f,0,0));
    s.create(1e6,.01);s.solve();
    CHECK(near(s.tr.linear_impulse[0],-.2));
    CHECK(near(s.info.torque[0][2]*dt,.1) && near(s.tr.angular_impulse[2],0));
}
void mask(unsigned flags,double dt,bool output){
    Scene s(output?"drive_output":"drive_hidden",flags,dt);
    auto& d=s.desc.desc;d.limits_are_forces=1;
    d.axis[0].drive={0,128,4,0,unsigned(output)};d.axis[0].target_velocity=8;
    s.create(output?4.:.001,.001);s.solve();
    CHECK(near(std::abs(s.tr.rows[0].velocity_total),4*dt));
    CHECK(near(std::abs(s.body.getLinearVelocity().x()),4*dt));
    CHECK(near(std::abs(s.tr.linear_impulse[0]),output?4*dt:0));
}
void threshold(unsigned flags,double dt,bool angular){
    Scene s(angular?"torque_equal":"force_equal",flags,dt);
    if(angular)s.desc.desc.angular_locked=1;
    else s.desc.desc.axis[0].motion=D6_LOCKED;
    auto load=[&](){
        if(angular)s.body.setAngularVelocity(btVector3(.25f,0,0));
        else s.body.setLinearVelocity(btVector3(.25f,0,0));
    };
    load();const double threshold=.25/dt;
    s.create(angular?1e6:threshold,angular?threshold:1e6);s.solve();
    CHECK(near(angular?s.tr.angular_impulse[0]:s.tr.linear_impulse[0],-.25));
    label=angular?"torque_exceeded":"force_exceeded";
    OK(h.thresholds(s.w,s.j,angular?1e6:threshold*.5,angular?threshold*.5:1e6));
    load();s.solve(true);
    CHECK(near(angular?s.tr.angular_impulse[0]:s.tr.linear_impulse[0],-.25));
    OK(h.control(s.w,s.j,D6X_REPAIR));
    OK(h.thresholds(s.w,s.j,1e6,1e6));OK(h.control(s.w,s.j,D6X_ENABLE));
    s.empty();load();label="repair";s.solve();
    D6CReportV2 report{};OK(c.report(s.w,s.j,&report,sizeof report));CHECK(!report.had_history);
    OK(h.control(s.w,s.j,D6X_DISABLE));s.empty();
    OK(h.info(s.w,s.j,&s.info,sizeof s.info));CHECK(!s.info.enabled && !s.info.feedback_valid);
    OK(h.control(s.w,s.j,D6X_ENABLE));s.empty();
    load();label="reenable";s.solve();
    OK(c.report(s.w,s.j,&report,sizeof report));CHECK(!report.had_history);
}
void magnitude(unsigned flags,double dt){
    Scene s("force_norm",flags,dt);
    s.desc.desc.axis[0].motion=s.desc.desc.axis[1].motion=D6_LOCKED;
    s.body.setLinearVelocity(btVector3(.1875f,.1875f,0));
    s.create(.25/dt,1e6);s.solve(true);
    CHECK(near(s.tr.linear_impulse[0],-.1875) && near(s.tr.linear_impulse[1],-.1875));
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"case,flags,dt,rows,position_total,velocity_initial,velocity_total,motion_x,final_x,px,py,lx,lz,com_torque_z,broken,feedback_valid\n");
    H m=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));OK(api.open(argv[1],std::strlen(argv[1]),&m));
    OK(api.acquire(m,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof c,&c));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof t,&t));
    for(unsigned flags:{0u,unsigned(D6T_RESTART)})for(double dt:{1./128,1./64}){
        bias(flags,dt);offset(flags,dt);mask(flags,dt,false);mask(flags,dt,true);
        threshold(flags,dt,false);threshold(flags,dt,true);magnitude(flags,dt);
    }
    CHECK(samples==52 && breaks==12);
    OK(api.release(session));OK(api.close(m));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("FEEDBACK PASS samples=%u breaks=%u equality=8 repair=8 reenable=8\n",samples,breaks);
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"feedback %s: %s\n",label,e.what());return 1;}
