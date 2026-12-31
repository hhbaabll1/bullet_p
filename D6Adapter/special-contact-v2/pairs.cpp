#include "scene.hpp"
namespace {
enum PairType { partner,platform,boxpatch,forceSpring,accelSpring };
void checkPair(int kind,int sign){
    btBoxShape table{btVector3(8,.5f,8)},cube{one*.5f};
    btSphereShape sphere(.5f);
    const bool dyn=kind==partner,kin=kind==platform;
    btRigidBody floor(dyn?1:0,nullptr,dyn?static_cast<btCollisionShape*>(&sphere):&table,dyn?one:zero);
    place(floor,-Y*.5f);
    if(kin)floor.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
    floor.setActivationState(DISABLE_DEACTIVATION);floor.setFlags(0);
    Rig f(Y*.5f,8,2);
    auto& b=f.body;
    if(kind==boxpatch)b.setCollisionShape(&cube);
    f.sim.addRigidBody(&floor);migrated::patch(f.sim,b,floor,0);
    auto& routes=f.sim.getContactRouting();
    if(kind>=forceSpring){
        btPhysXContactSceneShapeSettings shape;
        auto& v=shape.m_material.m_values;
        v.m_staticFriction=v.m_dynamicFriction=0;
        v.m_restitution=-2048;v.m_damping=32;
        if(kind==accelSpring)v.m_flags=BT_PHYSX_CONTACT_ACCELERATION_SPRING;
        CHECK(routes.setSceneShapeSettings(floor,shape).isOk());
    }
    b.setFriction(.5f);floor.setFriction(1);
    b.setRollingFriction(.125f);b.setSpinningFriction(.25f);
    auto& d=f.d.desc;d.frame[0].p.y=.5f;
    d.axis[1].drive={0,128,16,0,1};d.axis[1].target_velocity=-16;
    f.start();
    if(kin)CHECK(floor.setPhysXKinematicTarget(btTransform(btQuaternion(Y,sign*dt*10),-Y*.5f)));
    b.setLinearVelocity(-Y*6);
    const btScalar spin0=kin?0:btScalar(-sign*10);
    b.setAngularVelocity(Y*spin0);
    D6SReportV2 r{};
    OK(d6s_step(&h,f.w,&step,sizeof step,D6S_TORSION,&r,sizeof r));
    CHECK(f.sim.getTgsStatus().isOk() && routes.getStatus().isOk() && !routes.getSceneFallbackPairCount());
    CHECK(!f.sim.getBulletPreparedContactRowCount() && f.sim.getInterleavedIterationCount()==10*mixed);
    CHECK(f.sim.getBulletPreparedJointRowCount()==3*mixed && f.sim.getTgsPreparedRowCount()==1);
    CHECK(f.dispatcher.getNumManifolds()==1);
    const auto& m=*f.dispatcher.getManifoldByIndexInternal(0);
    auto* n=routes.getNormalImpulses(m);
    CHECK(n && n->size()==(kind==boxpatch?4:1));
    CHECK(r.patch_pairs==1 && r.roll_rows==unsigned(2*n->size()) && r.spin_rows==unsigned(n->size()));
    CHECK(r.updates==unsigned(30*n->size()));
    btScalar capped=0,total=0;
    for(int i=0;i<n->size();++i){
        const auto lambda=(*n)[i].m_impulse;
        CHECK(lambda>=0);
        capped+=btMin(btScalar(1),lambda);total+=lambda;
    }
    CHECK(total>0 && r.peak_spin>0);
    if(kind==boxpatch) CHECK(capped>1.1f);
    const auto change=b.getAngularVelocity().y()-spin0;
    NEAR(change,sign*.25f*capped);
    if(dyn)NEAR(floor.getAngularVelocity().y(),-change);
    if(kin)CHECK(sign*floor.getAngularVelocity().y()>9);
    D6XJointInfoV2 j{};OK(h.info(f.w,f.j,&j,sizeof j));
    CHECK(j.feedback_valid && j.prepare_calls==1 && btFabs(j.force[1][1])>1e-6);
    D6CReportV2 cache{};OK(history.report(f.w,f.j,&cache,sizeof cache));
    CHECK(cache.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2));
    std::fprintf(out,"%s,%d,%d,%d,%d,%.12g,%.12g,%.12g,%.12g\n",mixed?"3B":"2",native,kind,sign,n->size(),
        double(total),double(capped),double(change),double(floor.getAngularVelocity().y()));
    std::fflush(out);f.stop(floor);
}
void runSuite(){
    std::fprintf(out,"route,native,kind,sign,points,normal,capped,spin,other\n");
    for(mixed=0;mixed<2;++mixed)for(native=0;native<2;++native)
        for(int k=0;k<=accelSpring;++k)for(int sign:{1,-1})checkPair(k,sign);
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
