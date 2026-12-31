// A reference world receives only an independently computed angular increment.
// Both worlds keep their own state across consecutive physical steps.
#define main original_routing_main
#include "routing.cpp"
#undef main
#include <d6s/host.h>
#include <array>

namespace {
constexpr int nframes=3;
const int options[]={0,BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT,
    BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD,BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY};
int which=0,fast=0,policy=0;
struct Shot {
    std::array<btVector3,8> velocities;
    btScalar increment,normal,tangent,reaction;
    double drive;
    unsigned count;
};
using History=std::array<Shot,nframes>;
btVector3 expectedDelta(btRigidBody& b,btScalar cap){
    switch(options[which]){
        case BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT:
            return -(b.computeGyroscopicForceExplicit(cap)*b.getInvInertiaTensorWorld())*dt;
        case BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD:
            return b.computeGyroscopicImpulseImplicit_World(dt);
        case BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY:
            return b.computeGyroscopicImpulseImplicit_Body(dt);
        default:return zero;
    }
}
History advanceGyro(bool reference){
    btBoxShape box(btVector3(8,.5f,8));
    btRigidBody ground(0,nullptr,&box,zero);
    ground.setFlags(0);place(ground,-Y*.5f);
    Rig f(Y*.5f,8,2);
    auto& b=f.body;
    const btTransform initial(btQuaternion(btVector3(2,1,-3).normalized(),btScalar(.71)),Y*.5f);
    b.setMassProps(2,btVector3(1,2,4));
    b.setCenterOfMassTransform(initial);b.setInterpolationWorldTransform(initial);b.updateInertiaTensor();
    b.setFlags(reference?0:options[which]);
    f.sim.addRigidBody(&ground);migrated::patch(f.sim,b,ground,mu);
    auto& routes=f.sim.getContactRouting();
    if(policy&1)CHECK(b.setPhysXRuntimeSettings(btPhysXRuntimeSettings{}));
    if(policy>=2){
        btPhysXCpuSceneSettings settings;
        settings.m_enabled=true;
        settings.m_externalForcesEveryIteration=policy>=4;
        CHECK(routes.setCpuSceneSettings(settings).isOk());
    }
    btPhysXContactSceneShapeSettings shape;
    auto& mat=shape.m_material.m_values;
    mat.m_staticFriction=mat.m_dynamicFriction=mu;
    CHECK(routes.setSceneShapeSettings(ground,shape).isOk());
    auto& d=f.d.desc;
    d.frame[0].p.y=.5f;
    d.axis[0].drive={0,128,24,0,1};d.axis[0].target_velocity=16;
    d.axis[1].drive={0,128,16,0,1};d.axis[1].target_velocity=-16;
    f.start();
    b.setLinearVelocity(btVector3(3,-1,2));
    b.setAngularVelocity(fast?btVector3(38,-64,48):btVector3(1,-3,2));
    History result{};
    for(frame=1;frame<=nframes;++frame){
        b.applyTorque(btVector3(6,-4,8));
        b.applyCentralForce(btVector3(1,-4,2));
        const auto delta=expectedDelta(b,f.sim.getSolverInfo().m_maxGyroscopicForce);
        CHECK(which?delta.length()>1e-6:delta.length()==0);
        D6SReportV2 report{};
        if(reference){
            b.setAngularVelocity(b.getAngularVelocity()+delta);
            b.setFlags(0);
            OK(h.step(f.w,&step,sizeof step));
        }else{
            OK(d6s_step(&h,f.w,&step,sizeof step,D6S_GYRO,&report,sizeof report));
            CHECK(report.gyro_bodies==unsigned(which!=0));
        }
        CHECK(b.getFlags()==(reference?0:options[which]));
        CHECK(f.sim.getTgsStatus().isOk() && routes.getStatus().isOk());
        CHECK(!routes.getSceneFallbackPairCount() && !f.sim.getBulletPreparedContactRowCount());
        CHECK(f.sim.getTgsPreparedRowCount()==2 && f.sim.getBulletPreparedJointRowCount()==3*mixed);
        CHECK(f.sim.getInterleavedIterationCount()==10*mixed);
        D6CReportV2 cache{};OK(history.report(f.w,f.j,&cache,sizeof cache));
        CHECK(cache.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2));
        D6XJointInfoV2 info{};OK(h.info(f.w,f.j,&info,sizeof info));
        CHECK(info.prepare_calls==unsigned(frame) && info.feedback_valid && !info.broken && info.backend==D6X_TGS);
        CHECK(routes.getPairBackend(b,ground)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
        CHECK(f.dispatcher.getNumManifolds()==1 && routes.getPreparedNormalRowCount()==1);
        const auto& manifold=*f.dispatcher.getManifoldByIndexInternal(0);
        const auto* normal=routes.getNormalImpulses(manifold);
        const auto* tangent=routes.getFrictionImpulses(manifold);
        CHECK(normal && normal->size()==1 && tangent && tangent->size()==1);
        Shot& s=result[frame-1];s.velocities.fill(zero);
        s.increment=delta.length();s.count=report.gyro_bodies;
        s.normal=(*normal)[0].m_impulse;s.tangent=(*tangent)[0].getWorldImpulse().length();
        s.drive=info.force[1][0]*dt;s.reaction=f.reaction().length();
        CHECK(s.normal>1e-6 && s.tangent>1e-6 && std::abs(s.drive)>1e-6 && (!mixed || s.reaction>1e-6));
        for(int k=0;k<(mixed?2:1);++k){
            auto& p=k?f.follower:b;
            s.velocities[4*k]=p.getLinearVelocity();s.velocities[4*k+1]=p.getAngularVelocity();
            s.velocities[4*k+2]=p.getInterpolationLinearVelocity();s.velocities[4*k+3]=p.getInterpolationAngularVelocity();
        }
    }
    f.stop(ground);return result;
}
double difference(const Shot& a,const Shot& b){
    double gap=0;
    for(int k=0;k<(mixed?8:4);++k)for(int j=0;j<3;++j){
        const double err=std::abs(double(a.velocities[k][j])-double(b.velocities[k][j]));
        CHECK(std::isfinite(err));gap=std::max(gap,err);
    }
    return gap;
}
void compareGyro(){
    History off{};
    for(which=0;which<4;++which){
        const auto ref=advanceGyro(true),active=advanceGyro(false);
        if(!which)off=active;
        for(frame=1;frame<=nframes;++frame){
            int i=frame-1;
            const auto& shot=active[i];
            const auto gap=difference(shot,ref[i]),effect=difference(shot,off[i]);
            const auto& v=shot.velocities[0];const auto& w=shot.velocities[1];
            std::fprintf(out,"%d,%d,%s,%d,%d,%d,%d,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                policy,int(sizeof(btScalar)),mixed?"3B":"2",native,fast,which,frame,shot.count,double(ref[i].increment),
                gap,effect,double(shot.normal),double(shot.tangent),shot.drive,double(shot.reaction),
                double(v.x()),double(v.y()),double(v.z()),double(w.x()),double(w.y()),double(w.z()));
            std::fflush(out);
            CHECK(gap<=((native || sizeof(btScalar)==4)?6e-5:2e-10));
            CHECK(which?effect>1e-6:effect==0);
        }
    }
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"wx");CHECK(out);
    std::fprintf(out,"policy,bytes,route,native,fast,mode,frame,gyro_bodies,delta,max_velocity_error,off_effect,normal,tangent,drive,reaction,vx,vy,vz,wx,wy,wz\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof history,&history));
    for(policy=0;policy<6;++policy)for(mixed=0;mixed<2;++mixed)for(native=0;native<2;++native)for(fast=0;fast<2;++fast)
        compareGyro();
    CHECK(worlds==384);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("GYRO PASS bytes=%d pairs=192 frames=576 worlds=%u\n",int(sizeof(btScalar)),worlds);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"GYRO policy=%d mixed=%d native=%d fast=%d mode=%d frame=%d %s\n",policy,mixed,native,fast,which,frame,e.what());
    return 1;
}
