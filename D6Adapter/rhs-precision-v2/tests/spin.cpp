#define main free_trial_main
#include "free.cpp"
#undef main
namespace {
void spinCase(int turn){
    const int drift=(axis+1)%3;
    btVector3 p=zero,u=zero;
    p[drift]=512.;u[drift]=1./1024;
    Scene x(p,u,zero);
    x.body.setMassProps(2,btVector3(1,1,1));
    x.body.updateInertiaTensor();
    if(turn){
        D6InputV1 defaults{};OK(api.defaults(session,&defaults,sizeof defaults));
        D6XJointV2 q{};q.version=D6X_ABI_V2;q.size=sizeof q;q.id=555;q.backend=D6X_PGS;
        q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
        q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
        q.bodies[1]=x.id;q.desc=defaults.desc;
        q.desc.twist={0,128,16,0,0};q.desc.angular_velocity.x=8*sgn;
        q.desc.limits_are_forces=1;
        OK(rows.create(session,x.w,&q,sizeof q,0,D6J_SOURCE32,&x.joint[0]));
    }else{
        x.attach(0,axis,D6J_SOURCE32);
        btVector3 v=zero;v[axis]=sgn*.013223344556677;
        x.body.setAngularVelocity(v);
    }
    for(frame=1;frame<=32;++frame){
        const auto old=x.body.getCenterOfMassTransform();
        const auto av=x.body.getAngularVelocity();
        OK(x.step(D6Z_RHS32,1./128));
        D6ZInfoV2 z{};OK(spatial.read(x.w,x.joint[0],&z,sizeof z));
        CHECK(z.mode==D6Z_RHS32 && z.completed==unsigned(frame));
        const auto& pose=x.body.getCenterOfMassTransform();
        CHECK(pose.getOrigin()[drift]==p[drift]+frame/131072.);
        if(!turn){
            btTransform predicted;
            btTransformUtil::integrateTransform(old,u,av,1./128,predicted);
            CHECK(pose.getBasis()==predicted.getBasis());
            CHECK(x.body.getAngularVelocity()==av);
            CHECK(z.reserved==(8u<<axis));
        }else{
            CHECK(z.reserved==128);
            CHECK(x.body.getAngularVelocity().length2()>0);
        }
        std::fprintf(csv,"%d,%d,%d,%d,%u,%.17g,%.17g\n",axis,sgn,turn,frame,z.reserved,double(pose.getOrigin()[drift]),double(x.body.getAngularVelocity()[axis]));
    }
    x.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"axis,sign,drive,frame,mask,drift,spin\n");
    H m=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&m));OK(api.acquire(m,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
    OK(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof spatial,&spatial));
    for(axis=0;axis<3;++axis)for(int sign:{-1,1}){
        sgn=sign;spinCase(0);if(!axis)spinCase(1);
    }
    OK(api.release(session));OK(api.close(m));OK(api.can_unload());
    CHECK(!std::ferror(csv)&&!std::fclose(csv));
    CHECK(tests==8);puts("SPIN PASS 192 free and 64 driven frames");
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"spin failure axis=%d sign=%d frame=%d %s\n",axis,sgn,frame,e.what());return 1;
}
