// Reuse the precise external D6 world and PATCH setup from the routing suite.
// Both bodies are recreated for every change of material or gyroscopic flag.
#define main original_routing_main
#include "routing.cpp"
#undef main
namespace {
void probe(int group,int option) {
    btBoxShape box(btVector3(8,.5f,8));
    btRigidBody floor(0,nullptr,&box,zero);place(floor,-Y*.5f);
    Rig f(Y*.5f,8,2);
    auto& b=f.body;
    b.setMassProps(2,btVector3(1,2,4));b.updateInertiaTensor();
    f.sim.addRigidBody(&floor);
    const auto friction=group==6 && option==3?btScalar(0):mu;
    migrated::patch(f.sim,b,floor,friction);
    auto& routes=f.sim.getContactRouting();
    btPhysXContactSceneShapeSettings shape;
    auto& mat=shape.m_material.m_values;
    mat.m_staticFriction=mat.m_dynamicFriction=friction;
    CHECK(routes.setSceneShapeSettings(floor,shape).isOk());
    b.setFlags(0);
    b.setFriction(.5f);floor.setFriction(1);
    if(group==6 && (option==1 || option==2))
        floor.setAnisotropicFriction(option==1?btVector3(2,1,.5f):btVector3(.5f,1,2),
                                     btCollisionObject::CF_ANISOTROPIC_FRICTION);
    if(group==7 && option){
        b.setRollingFriction(.25f);floor.setRollingFriction(.25f);
        if(option>1) floor.setAnisotropicFriction(option==2?btVector3(2,1,.5f):btVector3(.5f,1,2),
                                      btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION);
    }
    const int mode[]={0,BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT,
        BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD,BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY};
    if(group==8)b.setFlags(mode[option]);
    auto& d=f.d.desc;
    d.frame[0].p.y=.5f;
    d.axis[0].drive={0,128,24,0,1};d.axis[0].target_velocity=16;
    d.axis[1].drive={0,128,16,0,1};d.axis[1].target_velocity=-16;
    f.start();
    b.setLinearVelocity(btVector3(3,-1,2));
    b.setAngularVelocity(btVector3(1,-3,2));b.applyTorque(btVector3(6,-4,8));
    frame=1;
    auto status=h.step(f.w,&step,sizeof step);
    btScalar normal=0,tangent=0;
    double drive=0,reaction=0;
    if(status==D6_OK){
        CHECK(f.sim.getTgsStatus().isOk() && routes.getStatus().isOk());
        CHECK(!routes.getSceneFallbackPairCount() && !f.sim.getBulletPreparedContactRowCount());
        CHECK(f.sim.getTgsPreparedRowCount()==2 && f.sim.getBulletPreparedJointRowCount()==3*mixed);
        CHECK(f.sim.getInterleavedIterationCount()==10*mixed);
        D6CReportV2 report{};OK(history.report(f.w,f.j,&report,sizeof report));
        CHECK(report.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2));
        D6XJointInfoV2 info{};OK(h.info(f.w,f.j,&info,sizeof info));
        CHECK(info.prepare_calls==1 && info.feedback_valid && !info.broken && info.backend==D6X_TGS);
        drive=info.force[1][0]*dt;reaction=f.reaction().length();
        CHECK(std::abs(drive)>1e-4 && (!mixed || reaction>1e-4));
        CHECK(routes.getPairBackend(b,floor)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
        CHECK(f.dispatcher.getNumManifolds()==1 && routes.getPreparedNormalRowCount()==1);
        const auto& m=*f.dispatcher.getManifoldByIndexInternal(0);
        const auto* n=routes.getNormalImpulses(m);
        const auto* t=routes.getFrictionImpulses(m);
        CHECK(n && n->size()==1);
        normal=(*n)[0].m_impulse;
        if(t && t->size())tangent=(*t)[0].getWorldImpulse().length();
        CHECK(normal>1e-4 && (!friction || tangent>1e-4));
    }
    const auto v=b.getLinearVelocity(),omega=b.getAngularVelocity();
    std::fprintf(out,"F%02d,%s,%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
        group,mixed?"3B":"2",native,option,int(status),drive,reaction,double(normal),double(tangent),
        double(v.x()),double(v.y()),double(v.z()),double(omega.x()),double(omega.y()),double(omega.z()));
    std::fflush(out);
    f.stop(floor);
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"wx");CHECK(out);
    std::fprintf(out,"id,route,native,option,status,d6_x,si_reaction,normal,tangent,vx,vy,vz,wx,wy,wz\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof history,&history));
    for(mixed=0;mixed<2;++mixed)for(native=0;native<2;++native)
        for(int g:{6,7,8})for(int n=0;n<4;++n)probe(g,n);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"loaded mixed=%d native=%d frame=%d %s\n",mixed,native,frame,e.what());return 1;
}
