#include "scene.hpp"
namespace {
enum Id { negative,zeroK,negativeRoll,notFinite,leak,dependent,missingSlide,
          missingRoll,missingTorsion,negativeSpin,conveyor,sharedZero,zeroResponse,
          invalidFlags,invalidMode,shortReport,wrongAbi,cold,substeps,disabled };
const int slide=btCollisionObject::CF_ANISOTROPIC_FRICTION;
const int roll=btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION;
void check(int id){
    Scene s(mu);
    auto& b=s.b;auto& f=s.f;auto& floor=s.floor;
    unsigned flags=D6S_ALL,why=D6S_MATERIAL;
    int expected=D6_UNSUPPORTED;
    int mode=slide;
    auto host=h;
    uint32_t bytes=sizeof(D6SReportV2);
    btVector3 k(2,1,.5f);
    b.setLinearVelocity(btVector3(2,-1,2));b.setAngularVelocity(btVector3(1,-3,2));
    switch(id){
    case negative:k.setX(-1);break;
    case zeroK:k.setX(0);break;
    case negativeRoll:mode=roll;k.setZ(-1);break;
    case notFinite:k.setX(std::numeric_limits<btScalar>::quiet_NaN());break;
    case leak:{
        const btTransform pose(btQuaternion(btVector3(0,0,1),btScalar(.6)),Y*.5f);
        b.setCenterOfMassTransform(pose);b.setInterpolationWorldTransform(pose);why=D6S_TANGENCY;break;
    }
    case dependent:k.setX(10000);why=D6S_GRAM;break;
    case missingSlide:flags&=~D6S_SLIDE;why=D6S_PERMISSION;break;
    case missingRoll:flags&=~D6S_ROLLING;mode=roll;why=D6S_PERMISSION;break;
    case missingTorsion:flags=D6S_SLIDE;b.setRollingFriction(.2f);why=D6S_PERMISSION;break;
    case negativeSpin:b.setSpinningFriction(-.1f);break;
    case conveyor:{
        btPhysXContactPairSettings p;
        p.m_enablePatchFriction=true;p.m_hasTargetVelocity=true;p.m_targetVelocity=X;
        CHECK(f.sim.getContactRouting().setPairBackend(b,floor,BT_CONSTRAINT_BACKEND_PHYSX_TGS,p).isOk());
        why=D6S_CONVEYOR;break;
    }
    case sharedZero:k.setZ(0);mode=slide|roll;break;
    case zeroResponse:b.setMassProps(1,zero);b.updateInertiaTensor();b.setRollingFriction(.2f);
        mode=roll;why=D6S_RESPONSE;break;
    case invalidFlags:flags=1024;why=D6S_OPTIONS;expected=D6_INVALID;break;
    case invalidMode:flags=D6S_ROLLING;why=D6S_OPTIONS;expected=D6_INVALID;break;
    case shortReport:--bytes;why=0;expected=D6_BUFFER_SIZE;break;
    case wrongAbi:host.scalar_bytes=12;why=0;expected=D6_ABI_MISMATCH;break;
    default:break;
    }
    D6SReportV2 rr{};
    if(id<cold){
        b.setAnisotropicFriction(k,mode);
        const int rc=d6s_step(&host,f.w,&step,sizeof step,flags,&rr,bytes);
        std::fprintf(out,"%s,%d,%d,%d,%u,0,0\n",mixed?"3B":"2",native,id,rc,rr.reason);std::fflush(out);
        CHECK(rc==expected && rr.reason==why);
        CHECK(!f.sim.getBulletPreparedContactRowCount());
        if(id>=invalidFlags){
            D6XJointInfoV2 info{};OK(h.info(f.w,f.j,&info,sizeof info));CHECK(!info.prepare_calls);
        }
    }else if(id==cold){
        b.setLinearVelocity(zero);b.setAngularVelocity(zero);
        for(int i=0;i<4;++i){
            const bool drop=i==2;
            auto result=s.run(drop?D6S_COLD:D6S_SLIDE);
            const auto& m=*f.dispatcher.getManifoldByIndexInternal(0);
            const auto* t=f.sim.getContactRouting().getFrictionImpulses(m);
            CHECK(t && t->size()==1);
            const bool reused=(*t)[0].m_reusedAnchor;
            std::fprintf(out,"%s,%d,%d,0,0,%d,%d\n",mixed?"3B":"2",native,id,i,int(reused));std::fflush(out);
            CHECK(reused==(i==1||i==3));
        }
    }else if(id==substeps){
        b.setMassProps(1,btVector3(1,2,4));b.updateInertiaTensor();
        b.setFlags(BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY);
        b.setRollingFriction(.125f);
        const auto r=s.run(D6S_ALL,3);
        CHECK(r.gyro_bodies==3 && r.roll_rows==6 && r.spin_rows==3 && r.updates==90);
        std::fprintf(out,"%s,%d,%d,0,0,3,0\n",mixed?"3B":"2",native,id);
    }else{
        OK(d6s_step(&h,f.w,&step,sizeof step,0,&rr,sizeof rr));CHECK(!rr.patch_pairs && !rr.flags);
        std::fprintf(out,"%s,%d,%d,0,0,0,0\n",mixed?"3B":"2",native,id);
    }
    s.stop();
}
void runSuite(){
    std::fprintf(out,"route,native,case,status,reason,frame,reused\n");
    for(mixed=0;mixed<2;++mixed)for(native=0;native<2;++native)for(int i=0;i<=disabled;++i)check(i);
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"wx");CHECK(out);
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof history,&history));
    runSuite();
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"mixed=%d native=%d frame=%d %s\n",mixed,native,frame,e.what());return 1;
}
