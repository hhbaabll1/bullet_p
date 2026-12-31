#define main free_trial_main
#include "free.cpp"
#undef main
#include <d6m/host.h>

namespace {
void paired(bool limit, bool restart, int steps, bool legacy) {
    int z=(axis+2)%3;
    btVector3 p=zero,u=zero;
    p[z]=sgn*512.;u[z]=sgn/1024.;u[axis]=limit?0:-1;
    Scene x(p,u,zero);
    btRigidBody b(1,nullptr,&x.shape,btVector3(1,1,1));
    b.setCenterOfMassTransform(x.body.getCenterOfMassTransform());
    b.setInterpolationWorldTransform(b.getCenterOfMassTransform());
    b.setFlags(0);b.setActivationState(DISABLE_DEACTIVATION);
    u[axis]=limit?1:2;b.setLinearVelocity(u);
    x.sim.addRigidBody(&b,1,0);
    H other=0;OK(x.sim.track(b,other));
    D6InputV1 defaults{};OK(api.defaults(session,&defaults,sizeof defaults));
    D6XJointV2 q{};q.version=D6X_ABI_V2;q.size=sizeof q;q.id=301;q.backend=D6X_PGS;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
    q.frame_space[0]=q.frame_space[1]=D6X_FRAME_COM;
    q.bodies[0]=x.id;q.bodies[1]=other;q.desc=defaults.desc;q.desc.limits_are_forces=1;
    auto& d=q.desc.axis[axis];
    d.motion=limit?D6_LIMITED:D6_LOCKED;
    if(limit){
        d.lower=-.0625f;d.upper=.0625f;
        d.limit.bounce_threshold=2;q.desc.linear_intervals_enabled=1;
    }
    H& j=x.joint[0];
    OK(rows.create(session,x.w,&q,sizeof q,0,D6J_SOURCE32,&j));
    const D6TOptionsV2 opts{D6T_ABI_V2,sizeof opts,4,1,restart?unsigned(D6T_RESTART):0,0};
    const D6XStepV2 tick{D6X_ABI_V2,sizeof tick,unsigned(steps),0,1./128};
    for(frame=steps;frame<=32;frame+=steps){
        if(legacy)OK(motion.step(x.w,&opts,sizeof opts,&tick,sizeof tick));
        else OK(spatial.step(x.w,&opts,sizeof opts,&tick,sizeof tick,D6Z_RHS32));
        D6VTraceV2 tr{};OK(motion.read(x.w,j,&tr,sizeof tr));
        const auto& ph=tr.paired.phase;
        CHECK(ph.completed==unsigned(frame) && ph.count==(limit?2u:1u) && ph.integrated==3);
        CHECK(x.completed()==unsigned(frame));
        if(!legacy){
            D6ZInfoV2 info{};OK(spatial.read(x.w,j,&info,sizeof info));
            CHECK(info.mode==D6Z_RHS32 && info.position_bytes==8 && info.reserved==(9u<<axis));
        }
        for(auto* body:{&x.body,&b}){
            CHECK(body->getCenterOfMassPosition()[z]==p[z]+(legacy?0.:sgn*frame/131072.));
            CHECK(body->getLinearVelocity()[z]==u[z]);
        }
        for(unsigned n=0;n<ph.count;++n){
            const auto& y=ph.rows[n];
            std::fprintf(csv,"%s,%d,%d,%d,%d,%d,%d,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                limit?"limit_pair":"lock_x_pair",axis,sgn,int(restart),steps,int(legacy),frame,n,
                y.position_rhs,y.velocity_rhs,y.position_total,y.velocity_total,y.lower,y.upper,
                x.body.getCenterOfMassPosition()[axis],b.getCenterOfMassPosition()[axis]);
        }
    }
    OK(host.destroy(x.w,j));j=0;OK(x.sim.untrack(other));x.sim.removeRigidBody(&b);x.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"case,axis,sign,restart,batch,legacy,frame,row,position_rhs,velocity_rhs,position_total,velocity_total,lower,upper,xa,xb\n");
    H m=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&m));OK(api.acquire(m,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
    OK(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof motion,&motion));
    OK(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof spatial,&spatial));
    for(axis=0;axis<3;++axis)for(int sign:{1,-1}){
        sgn=sign;
        for(int batch:{1,4})for(bool restart:{false,true})for(bool limit:{false,true})for(bool legacy:{false,true})
            paired(limit,restart,batch,legacy);
    }
    OK(api.release(session));OK(api.close(m));OK(api.can_unload());
    CHECK(!std::ferror(csv)&&!std::fclose(csv));
    CHECK(tests==96);
    puts("PAIRED PASS 96 worlds 3072 substeps");
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"paired failure axis=%d sign=%d frame=%d tests=%u %s\n",axis,sgn,frame,tests,e.what());return 1;
}
