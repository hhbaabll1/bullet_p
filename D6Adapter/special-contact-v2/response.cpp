#include "scene.hpp"
namespace {
void unit(bool rolling,btScalar scale,int sign){
    // One unsaturated iteration. Equal initial lateral speeds eliminate
    // the first SI correction. I=1, m=1, radius=.5, tangent along X.
    Scene s(rolling?0:mu);
    auto& f=s.f;auto& b=s.b;
    f.sim.setTgsIterations(1,0);f.sim.getSolverInfo().m_numIterations=1;
    const btScalar v=btScalar(.0625)*sign;
    s.floor.setAnisotropicFriction(btVector3(scale,1,1),rolling?
        btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION:btCollisionObject::CF_ANISOTROPIC_FRICTION);
    if(rolling){b.setRollingFriction(2);b.setAngularVelocity(X*v);}
    const auto velocity=rolling?-Y*2:X*v-Y*2;
    b.setLinearVelocity(velocity);if(mixed)f.follower.setLinearVelocity(velocity);
    D6SReportV2 r{};OK(d6s_step(&h,f.w,&step,sizeof step,D6S_ALL,&r,sizeof r));
    CHECK(f.sim.getTgsStatus().isOk() && f.sim.getContactRouting().getStatus().isOk());
    CHECK(f.sim.getTgsPreparedRowCount()==1 && f.sim.getInterleavedIterationCount()==mixed);
    CHECK(!f.sim.getBulletPreparedContactRowCount() && !f.sim.getContactRouting().getSceneFallbackPairCount());
    CHECK(r.patch_pairs==1 && r.updates==unsigned(rolling?3:0));
    CHECK(f.dispatcher.getNumManifolds()==1);
    auto& m=*f.dispatcher.getManifoldByIndexInternal(0);
    auto* n=f.sim.getContactRouting().getNormalImpulses(m);
    auto* t=f.sim.getContactRouting().getFrictionImpulses(m);
    CHECK(n && n->size()==1 && (*n)[0].m_impulse>1 && t && t->size()==1);
    double actual=0,expected=0;
    if(rolling){
        expected=btFabs(v)*.8/scale;actual=r.peak_roll;
        NEAR(b.getAngularVelocity().x(),v*.2);
    }else{
        expected=btFabs(v)*.8/(1.25*scale);actual=btFabs((*t)[0].m_impulses[0]);
        NEAR(b.getLinearVelocity().x(),.36*v);
        NEAR(b.getAngularVelocity().z(),-.32*v);
    }
    NEAR(actual,expected);
    std::fprintf(out,"%s,%d,%d,%.12g,%d,%.12g,%.12g\n",mixed?"3B":"2",native,int(rolling),double(scale),sign,actual,expected);
    std::fflush(out);s.stop();
}
void runSuite(){
    std::fprintf(out,"route,native,rolling,scale,sign,impulse,expected\n");
    for(mixed=0;mixed<2;++mixed)for(native=0;native<2;++native)for(int sign:{1,-1})
        for(auto s:{.25f,1.f,3.f})for(bool rolling:{false,true})unit(rolling,s,sign);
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
