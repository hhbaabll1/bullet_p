#define main free_trial_main
#include "free.cpp"
#undef main
#include <d6m/host.h>
#include <d6i/host.h>
#include <vector>
namespace {
std::vector<double> runPeer(bool rhs,bool restart) {
    const int drift=(axis+1)%3;
    btVector3 p=zero,u=zero;
    u[axis]=-.125*sgn;
    u[drift]=1./1024;
    p[drift]=512; p[axis]=.03125*sgn;
    Scene x(p,u,zero);
    x.attach(0,axis,D6J_SOURCE32);
    btRigidBody b(1,nullptr,&x.shape,btVector3(1,1,1));
    b.setCenterOfMassTransform(x.body.getCenterOfMassTransform());
    b.setInterpolationWorldTransform(b.getCenterOfMassTransform());
    b.setFlags(0);b.setActivationState(DISABLE_DEACTIVATION);
    u[axis]=sgn*1.25;b.setLinearVelocity(u);
    x.sim.addRigidBody(&b,1,0);
    btPoint2PointConstraint peer(x.body,b,zero,zero);
    btJointFeedback fb{};peer.enableFeedback(true);peer.setJointFeedback(&fb);
    x.sim.addConstraint(&peer,true);
    CHECK(x.sim.setConstraintBackend(&peer,BT_CONSTRAINT_BACKEND_BULLET).isOk());
    std::vector<double> answer;
    auto opts=options;
    opts.flags=unsigned(D6T_NATIVE)|(restart?unsigned(D6T_RESTART):0u);
    const D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,1./128};
    if(rhs){
        for(unsigned f:{unsigned(D6T_INTERLEAVED),unsigned(D6T_CONTACTS)}){
            auto invalid=opts;invalid.flags|=f;
            const auto pos=x.body.getCenterOfMassTransform();
            CHECK(spatial.step(x.w,&invalid,sizeof invalid,&tick,sizeof tick,D6Z_RHS32)==D6_UNSUPPORTED);
            CHECK(x.completed()==0 && x.body.getCenterOfMassTransform()==pos);
        }
    }
    double d6=0,point=0;
    for(frame=1;frame<=32;++frame){
        btVector3 f=zero;f[axis]=sgn*3;
        b.applyCentralForce(f);
        if(rhs)OK(spatial.step(x.w,&opts,sizeof opts,&tick,sizeof tick,D6Z_RHS32));
        else OK(motion.step(x.w,&opts,sizeof opts,&tick,sizeof tick));
        D6VTraceV2 tr{};OK(motion.read(x.w,x.joint[0],&tr,sizeof tr));
        const auto& ph=tr.paired.phase;
        CHECK(ph.count==1 && unsigned(frame)==ph.completed && tr.body[1].bytes==8);
        if(rhs){
            D6ZInfoV2 z{};OK(spatial.read(x.w,x.joint[0],&z,sizeof z));
            CHECK(z.mode==D6Z_RHS32 && z.reserved==0 && z.position_bytes==8);
        }
        CHECK(x.body.getCenterOfMassPosition()[drift]==512.+frame/131072.);
        d6=std::max(d6,std::abs(ph.rows[0].velocity_total));
        point=std::max(point,std::abs(double(fb.m_appliedForceBodyB[axis])));
        for(auto* rb:{&x.body,&b})for(int k=0;k<3;++k){
            answer.push_back(rb->getCenterOfMassPosition()[k]);
            answer.push_back(rb->getLinearVelocity()[k]);
        }
        for(double q:{ph.rows[0].position_rhs,ph.rows[0].velocity_rhs,ph.rows[0].position_total,
                      ph.rows[0].velocity_total,double(fb.m_appliedForceBodyB[axis])})answer.push_back(q);
    }
    CHECK(d6>0 && point>0);
    std::fprintf(csv,"%d,%d,%d,%d,32,%.17g,%.17g\n",axis,sgn,int(restart),int(rhs),d6,point);
    x.sim.removeConstraint(&peer);x.sim.removeRigidBody(&b);x.close();
    return answer;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"axis,sign,restart,rhs,frames,d6_impulse,native_force\n");
    H m=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&m));
    OK(api.acquire(m,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
    OK(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof motion,&motion));
    OK(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof spatial,&spatial));
    for(axis=0;axis<3;++axis)for(int sign:{1,-1})for(bool restart:{false,true}){
        sgn=sign;
        auto a=runPeer(false,restart);
        auto b=runPeer(true,restart);
        CHECK(a==b);
    }
    OK(api.release(session));OK(api.close(m));OK(api.can_unload());
    CHECK(!std::ferror(csv)&&!std::fclose(csv));
    puts("PEER PASS 12 pairs 768 frames 24 unsupported, 6528 values equal");
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"native failure axis=%d sign=%d frame=%d %s\n",axis,sgn,frame,e.what());return 1;
}
