#include "scene.hpp"
namespace {
enum CaseId { spinAlone,rollOnly,both,oneAxis,zeroAxes,boundaryAxis,scaled,clamped,
              coexist,combined,rotated,thin,reverse };
void probe(int id,bool strong){
    const bool twist=id==coexist || id==combined;
    Scene s(twist?mu:0,twist);
    auto& b=s.b;auto& floor=s.floor;
    const btScalar r=id==spinAlone?0:id==clamped?40:.25f;
    b.setRollingFriction(r);floor.setRollingFriction(r);
    const btScalar spin=id==rollOnly?0:.125f;
    b.setSpinningFriction(spin);floor.setSpinningFriction(spin);
    btVector3 k=one;
    if(id==oneAxis)k={0,1,1};
    if(id==zeroAxes)k={0,1,0};
    if(id==boundaryAxis)k={btScalar(.001),1,btScalar(.000999)};
    if(id==scaled||id==combined||id==rotated||id==reverse)k={2,1,.5f};
    if(id==thin)k={btScalar(.00101),1,btScalar(.00099)};
    if(id==rotated){
        const btTransform pose(btQuaternion(Y,btScalar(.45)),-Y*.5f);
        floor.setCenterOfMassTransform(pose);floor.setInterpolationWorldTransform(pose);
    }
    floor.setAnisotropicFriction(k,int(btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION)|
        (id==combined?int(btCollisionObject::CF_ANISOTROPIC_FRICTION):0));
    const auto basis=floor.getWorldTransform().getBasis();
    const btScalar sign=id==reverse?-1:1;
    const btVector3 w0=twist?btVector3(0,20,0):basis*btVector3(20,18,-25)*sign;
    b.setAngularVelocity(w0);b.setLinearVelocity(-Y*(strong?btScalar(3):btScalar(.1)));
    if(id==combined)b.setLinearVelocity(b.getLinearVelocity()+X*3);
    const auto rr=s.run();
    auto& routes=s.f.sim.getContactRouting();
    const auto& m=*s.f.dispatcher.getManifoldByIndexInternal(0);
    const auto* n=routes.getNormalImpulses(m);
    CHECK(n && n->size()==1);
    const btScalar normal=(*n)[0].m_impulse;
    CHECK(strong?normal>1:(normal>0 && normal<1));
    const bool x=k.x()>0.001,z=k.z()>0.001;
    const int axes=r>0?(int(x)+int(z)):0;
    CHECK(rr.roll_rows==unsigned(axes) && rr.spin_rows==unsigned(r>0));
    CHECK(rr.omitted_axes==unsigned(r>0?2-axes:0));
    CHECK(rr.updates==10*(rr.roll_rows+rr.spin_rows));
    CHECK(rr.peak_roll<=rr.peak_bound && rr.peak_spin<=rr.peak_bound);
    CHECK(rr.slide_patches==unsigned(id==combined));
    CHECK(routes.getPreparedTorsionalRowCount()==int(twist));
    const auto load=btMin(normal,btScalar(1));
    const auto cap=btMin(btScalar(10),btScalar(1.5)*r)*load;
    const auto spinCap=r>0?btScalar(1.5)*spin*load:0;
    const btVector3 measured=b.getAngularVelocity()-w0;
    double error=0;
    if(!twist){
        // Plane-space is constructed in the world tangent plane. Compute
        // the expected torque via the three material principal directions.
        const btVector3 raw=btVector3(x?-cap:0,0,z?cap:0)*sign;
        btVector3 expected=-Y*(spinCap*sign);
        for(int a=0;a<3;++a){
            auto principal=basis.getColumn(a);
            expected+=principal*(k[a]*principal.dot(raw));
        }
        error=(expected-measured).length();
        NEAR(error,0);
    }else{
        const auto* nativeTwist=routes.getTorsionalImpulses(m);
        CHECK(nativeTwist && nativeTwist->size()==1);
        const auto twistY=(*nativeTwist)[0].getWorldAngularImpulse().y()*(m.getBody0()==&b?1:-1);
        CHECK(twistY<0 && rr.peak_spin>0);
        error=std::abs(measured.y()-twistY+spinCap);
        NEAR(error,0);
    }
    std::fprintf(out,"%s,%d,%d,%d,%.12g,%.12g,%.12g,%u,%u,%u,%.12g,%.12g,%.12g,%.12g\n",
        mixed?"3B":"2",native,id,int(strong),double(normal),double(cap),double(spinCap),
        unsigned(rr.roll_rows),unsigned(rr.spin_rows),unsigned(rr.omitted_axes),rr.peak_roll,rr.peak_spin,rr.peak_bound,error);
    std::fflush(out);s.stop();
}
void runSuite(){
    std::fprintf(out,"route,native,case,strong,normal,roll_cap,spin_cap,roll_rows,spin_rows,omitted,peak_roll,peak_spin,peak_bound,angular_error\n");
    for(mixed=0;mixed<2;++mixed)for(native=0;native<2;++native)
        for(int i=0;i<=reverse;++i)for(bool strong:{false,true})probe(i,strong);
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
