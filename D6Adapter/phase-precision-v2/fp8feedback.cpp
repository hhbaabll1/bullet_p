// Independent two-phase wrench and break tests. Only the public adapter ABI
// is used. A unit-mass body and dyadic dt make the equality tests exact.
#include <d6h/host.h>
#include <d6j/host.h>
#include <d6t/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using H=D6XHandle;
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" " #x);}while(0)
#define OK(x) do{auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::to_string(__LINE__)+" " #x " rc="+std::to_string(rc_));}while(0)
D6XApiV2 api{};
D6XHostV2 host{};
D6JHostV2 rows{};
D6THostV2 legacy{};
D6HHostV2 phased{};
H session=0;
FILE* out=nullptr;
const char* stage="setup";
unsigned policy=0,flags=0,samples=0,broken=0,lowForce=0,lowTorque=0;
const double dt=1./128;
const btVector3 zero(0,0,0);

struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape shape{.125f};
    btRigidBody body{1,nullptr,&shape,btVector3(1,1,1)};
    d6x::World world{&dispatcher,&broad,&config};
    H w=0,id=0,j=0;
    D6XJointV2 desc{};
    D6HTraceV2 record{};
    D6XJointInfoV2 info{};
    explicit Scene(const char* name){
        stage=name;
        OK(world.bind(w));world.setGravity(zero);
        auto& si=world.getSolverInfo();
        si.m_solverMode=0;si.m_splitImpulse=false;si.m_numIterations=6;
        si.m_leastSquaresResidualThreshold=-1;
        body.setFlags(0);body.setActivationState(DISABLE_DEACTIVATION);
        world.addRigidBody(&body,1,0);OK(world.track(body,id));
        D6InputV1 defaults{};OK(api.defaults(session,&defaults,sizeof defaults));
        desc.version=D6X_ABI_V2;desc.size=sizeof desc;desc.id=13;desc.backend=D6X_PGS;
        desc.bodies[0]=id;desc.frame_space[0]=D6X_FRAME_COM;desc.frame_space[1]=D6X_FRAME_WORLD;
        desc.actor_in_com[0]=desc.actor_in_com[1]=d6::identityPose();
        desc.desc=defaults.desc;desc.desc.preprocessing=D6_PRE_LEGACY;
    }
    ~Scene(){
        if(j)host.destroy(w,j);
        if(id)world.untrack(id);
        if(body.isInWorld())world.removeRigidBody(&body);
        if(w)world.unbind();
    }
    void solve(double f,double torque,bool expectBreak=false,unsigned count=1){
        OK(rows.create(session,w,&desc,sizeof desc,0,policy,&j));
        OK(host.thresholds(w,j,f,torque));
        D6TOptionsV2 opt{D6T_ABI_V2,sizeof opt,4,2,flags,0};
        D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,dt};
        OK(phased.step(w,&opt,sizeof opt,&tick,sizeof tick));
        OK(phased.read(w,j,&record,sizeof record));
        OK(host.info(w,j,&info,sizeof info));
        D6TTraceV2 old{};
        OK(legacy.read(w,j,&old,sizeof old));
        const auto& tr=record.phase;
        CHECK(record.policy==policy && record.feedback_bytes==(policy==D6J_SOURCE32?4u:8u));
        CHECK(tr.count==count && tr.completed==1 && tr.flags==flags && tr.integrated==1);
        CHECK(old.completed==tr.completed && old.count==count && old.broken==tr.broken);
        CHECK(tr.position_iterations==4 && tr.velocity_iterations==2);
        for(unsigned i=0;i<count;++i){
            const auto& r=tr.rows[i];
            CHECK(r.position_initial==0 && r.velocity_initial==((flags&D6T_RESTART)?0:r.position_total));
            CHECK(old.rows[i].velocity_total==r.velocity_total);
        }
        const auto& r=tr.rows[0];
        std::fprintf(out,"%zu,%u,%s,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%u,%u\n",
            sizeof(btScalar),policy,stage,flags,record.feedback_bytes,f,torque,
            r.position_total,r.velocity_initial,r.velocity_total,tr.linear_impulse[0],tr.angular_impulse[0],
            tr.angular_impulse[2],info.force[0][0],info.torque[0][0],info.torque[0][2],tr.broken,info.feedback_valid);
        ++samples;
        CHECK(bool(tr.broken)==expectBreak && bool(info.broken)==expectBreak);
        CHECK(bool(info.enabled)!=expectBreak && bool(info.feedback_valid)!=expectBreak);
        for(int i=0;i<3;++i){
            CHECK(tr.linear_impulse[i]==old.linear_impulse[i] && tr.angular_impulse[i]==old.angular_impulse[i]);
            if(!expectBreak){
                CHECK(info.host_linear_impulse[i]==tr.linear_impulse[i]);
                CHECK(info.host_angular_impulse[i]==tr.angular_impulse[i]);
                CHECK(info.force[0][i]*dt==tr.linear_impulse[i]);
            }
        }
        if(expectBreak){
            ++broken;
            OK(host.control(w,j,D6X_REPAIR));
            OK(host.control(w,j,D6X_ENABLE));
            D6HTraceV2 cleared{};
            CHECK(phased.read(w,j,&cleared,sizeof cleared)==D6X_NO_SAMPLE);
            CHECK(legacy.read(w,j,&old,sizeof old)==D6X_NO_SAMPLE);
        }
    }
};

void boundary(bool angular,int side){
    Scene s(angular?(side<0?"torque_below":side?"torque_above":"torque_equal"):
                    (side<0?"force_below":side?"force_above":"force_equal"));
    const double value=.25+std::ldexp(1.,-30);
    // SOURCE32 and MIXED64 prepare this unit row's RHS at source width.
    const double expected=policy==D6J_HOST64?value:double(float(value));
    const double equal=expected/dt;
    const double toward=side<0?0.:1.e6;
    const double threshold=!side?equal:(policy==D6J_SOURCE32?
        double(std::nextafter(float(equal),float(toward))):std::nextafter(equal,toward));
    if(angular){
        s.desc.desc.angular_locked=1;
        s.body.setAngularVelocity(btVector3(btScalar(value),0,0));
    }else{
        s.desc.desc.axis[0].motion=D6_LOCKED;
        s.body.setLinearVelocity(btVector3(btScalar(value),0,0));
    }
    s.solve(angular?1.e6:threshold,angular?threshold:1.e6,side<0);
    const auto& tr=s.record.phase;
    const double impulse=angular?tr.angular_impulse[0]:tr.linear_impulse[0];
    // The angular lock uses a half-angle Jacobian at identity.
    CHECK(impulse==-expected && std::abs(tr.rows[0].velocity_total)==(angular?2.:1.)*expected);
    if(side>=0){
        const double load=angular?s.info.torque[0][0]:s.info.force[0][0];
        CHECK(load*dt==impulse);
        if(policy==D6J_HOST64){
            CHECK(double(float(load))!=load);
            if(angular)++lowTorque;else ++lowForce;
        }
    }
}
void offset(){
    Scene s("com_to_anchor");
    auto& d=s.desc.desc;
    d.axis[0].motion=D6_LOCKED;d.frame[0].p.y=d.frame[1].p.y=.5f;
    s.body.setLinearVelocity(btVector3(.25,0,0));
    s.solve(1.e6,.001);
    const auto& tr=s.record.phase;
    const double p=tr.linear_impulse[0];
    CHECK(std::abs(p+.2)<1.e-7 && std::abs(tr.rows[0].velocity_total)==-p);
    CHECK(s.info.torque[0][2]*dt==-.5*p && tr.angular_impulse[2]==0);
    if(policy==D6J_HOST64){
        CHECK(double(float(p))!=p && double(float(s.info.torque[0][2]))!=s.info.torque[0][2]);
        ++lowTorque;++lowForce;
    }
}
void bias(){
    Scene s("position_only");
    btTransform pose=btTransform::getIdentity();pose.getOrigin().setX(.0625f);
    s.body.setCenterOfMassTransform(pose);s.body.setInterpolationWorldTransform(pose);
    s.desc.desc.axis[0].motion=D6_LOCKED;
    s.solve(.001,.001);
    const auto& tr=s.record.phase;
    CHECK(std::abs(tr.rows[0].position_total)>.01 && tr.rows[0].velocity_total==0);
    CHECK(tr.linear_impulse[0]==0 && s.info.force[0][0]==0);
}
void masked(bool output){
    Scene s(output?"drive_output":"drive_hidden");
    auto& d=s.desc.desc;d.limits_are_forces=1;
    d.axis[0].drive={0,128,4,0,unsigned(output)};d.axis[0].target_velocity=8;
    s.solve(output?4.:.001,.001);
    const auto& tr=s.record.phase;
    CHECK(std::abs(tr.rows[0].velocity_total)==4*dt);
    CHECK(std::abs(tr.linear_impulse[0])==(output?4*dt:0));
}
void norm(){
    Scene s("force_norm");
    s.desc.desc.axis[0].motion=s.desc.desc.axis[1].motion=D6_LOCKED;
    s.body.setLinearVelocity(btVector3(.1875,.1875,0));
    s.solve(.25/dt,1.e6,true,2);
    const auto& tr=s.record.phase;
    CHECK(tr.linear_impulse[0]==-.1875 && tr.linear_impulse[1]==-.1875);
}
void run(unsigned mode){
    policy=mode;
    for(unsigned f:{0u,unsigned(D6T_RESTART)}){
        flags=f;
        for(int side=-1;side<=1;++side){boundary(false,side);boundary(true,side);}
        offset();bias();masked(false);masked(true);norm();
    }
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"width,policy,case,flags,feedback_bytes,force_limit,torque_limit,position_total,velocity_initial,velocity_total,px,lx,lz,com_fx,com_tx,com_tz,broken,feedback_valid\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof legacy,&legacy));
    OK(api.extension(session,D6H_EXT_HOST,D6X_ABI_V2,sizeof phased,&phased));
    run(D6J_SOURCE32);
    if(sizeof(btScalar)==8){run(D6J_MIXED64);run(D6J_HOST64);CHECK(lowForce==6 && lowTorque==6);}
    CHECK(samples==(sizeof(btScalar)==8?66u:22u) && broken==(sizeof(btScalar)==8?18u:6u));
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("FP8 FEEDBACK PASS host=%zu samples=%u breaks=%u low_force=%u low_torque=%u\n",
                sizeof(btScalar),samples,broken,lowForce,lowTorque);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"FP8 feedback policy=%u flags=%u case=%s %s\n",policy,flags,stage,e.what());return 1;
}
