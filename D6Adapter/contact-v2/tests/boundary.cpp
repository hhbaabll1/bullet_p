// The motor remains saturated. Changing only one contact endpoint must
// invalidate a D6 history even if every row count stays identical.
#include <d6f/host.h>
#include <tgs_settings.hpp>
#include "world_fixture.hpp"
namespace {
D6THostV2 phases{};
D6CHostV2 cache{};
unsigned frames=0,changes=0,stable=0;
const char* stage="";
void run(int mixed,int cpu,int native){
    Case f;
    auto& sim=f.sim;
    sim.setTgsNativeFloatArithmetic(native);
    sim.setTgsIterations(2,1);
    auto& route=sim.getContactRouting();
    if(cpu){
        btPhysXCpuSceneSettings settings;settings.m_enabled=true;
        CHECK(route.setCpuSceneSettings(settings).isOk());
    }
    CHECK(route.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true).isOk());
    f.d.backend=D6X_TGS;
    f.d.desc.limits_are_forces=1;f.d.desc.axis[0].motion=D6_FREE;
    f.d.desc.axis[0].drive={0,128,4,0,1};f.d.desc.axis[0].target_velocity=16;
    // Isolate topology from orientation/basis and world-inertia changes.
    f.body.setMassProps(1,zero);f.body.updateInertiaTensor();
    f.create();
    btRigidBody other(1,nullptr,&f.shape,btVector3(1,1,1));
    btPoint2PointConstraint p(f.body,other,zero,zero);
    if(mixed){
        other.setFlags(0);other.setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(&other,1,0);OK(d6::addBulletPGS(sim,p,true));
    }
    D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,7,0};
    OK(cache.configure(f.w,f.j,&opt,sizeof opt));
    btStaticPlaneShape box(btVector3(0,1,0),0);
    btRigidBody a(0,nullptr,&box),b(0,nullptr,&box);
    btTransform tr=btTransform::getIdentity();tr.getOrigin().setY(-.5);
    a.setCenterOfMassTransform(tr);b.setCenterOfMassTransform(tr);
    auto next=[&](const char* name,int normals,int reason){
        stage=name;
        OK(h.step(f.w,&step,sizeof step));
        D6CReportV2 v{};OK(cache.report(f.w,f.j,&v,sizeof v));
        std::fprintf(out,"%d,%d,%d,%s,%d,%d,%d,%.12g\n",mixed,cpu,native,stage,
            route.getPreparedNormalRowCount(),route.getPreparedFrictionRowCount(),int(v.admission),v.seed[0]);
        CHECK(route.getStatus().isOk() && sim.getTgsStatus().isOk());
        CHECK(!sim.getBulletPreparedContactRowCount() && !route.getSceneFallbackPairCount());
        CHECK(route.getPreparedNormalRowCount()==normals);
        CHECK(route.getPreparedFrictionRowCount()==2*normals);
        CHECK(v.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2) && v.cpu==cpu && v.native_float==native);
        CHECK(v.capture==D6_REUSE_READY && v.active_count==1 && !v.velocity_seed_rows);
        if(reason>=0)CHECK(int(v.admission)==reason && v.had_history);
        const bool hit=reason==D6_REUSE_READY;
        CHECK(v.position_seed_rows==unsigned(hit) && v.nonzero_seed_rows==unsigned(hit));
        CHECK(std::abs(std::abs(v.seed[0])-(hit?4*step.dt:0.))<3e-6);
        ++frames;changes+=reason==D6_REUSE_TOPOLOGY_CHANGED;stable+=hit;
    };
    next("empty",0,-1);next("empty_again",0,D6_REUSE_READY);
    sim.addRigidBody(&a);next("land",1,D6_REUSE_TOPOLOGY_CHANGED);next("support",1,D6_REUSE_READY);
    sim.removeRigidBody(&a);sim.addRigidBody(&b);
    next("swap",1,D6_REUSE_TOPOLOGY_CHANGED);next("support_b",1,D6_REUSE_READY);
    sim.removeRigidBody(&b);next("leave",0,D6_REUSE_TOPOLOGY_CHANGED);next("free",0,D6_REUSE_READY);
    sim.addRigidBody(&a);next("return",1,D6_REUSE_TOPOLOGY_CHANGED);next("again",1,D6_REUSE_READY);
    sim.removeRigidBody(&a);
    if(mixed){sim.removeConstraint(&p);sim.removeRigidBody(&other);}
    f.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"mixed,cpu,native,stage,normal,friction,admission,seed\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    CHECK(d6f_contact_version()==D6F_CONTACT_V2);
    for(int m:{0,1})for(int c:{0,1})for(int n:{0,1})run(m,c,n);
    CHECK(frames==80 && changes==32 && stable==40);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("CONTACT PASS frames=%u changes=%u stable=%u\n",frames,changes,stable);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"boundary %s frames=%u %s\n",stage,frames,e.what());return 1;
}
