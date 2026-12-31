#define main routing_main
#include "routing.cpp"
#undef main
#include <d6s/host.h>
namespace {
struct Scene {
    btBoxShape box{btVector3(8,.5f,8)};
    btRigidBody floor{0,nullptr,&box,zero};
    Rig f{Y*.5f,8,2};
    btRigidBody& b=f.body;
    Scene(btScalar friction=0,bool twist=false){
        place(floor,-Y*.5f);
        f.sim.addRigidBody(&floor);
        b.setFlags(0);b.setFriction(.5f);floor.setFriction(1);
        migrated::patch(f.sim,b,floor,friction);
        if(twist){
            btPhysXContactSceneShapeSettings s;
            s.m_endpoint.m_minTorsionalPatchRadius=.25f;
            s.m_material.m_values.m_staticFriction=s.m_material.m_values.m_dynamicFriction=friction;
            CHECK(f.sim.getContactRouting().setSceneShapeSettings(floor,s).isOk());
        }
        auto& d=f.d.desc;
        d.frame[0].p.y=.5f;
        d.axis[1].drive={0,128,16,0,1};d.axis[1].target_velocity=-16;
        f.start();frame=0;
    }
    D6SReportV2 run(unsigned bits=D6S_ALL,int count=1){
        auto s=step;s.substeps=count;frame+=count;
        D6SReportV2 rr{};
        OK(d6s_step(&h,f.w,&s,sizeof s,bits,&rr,sizeof rr));
        CHECK(rr.reason==0 && rr.substeps==unsigned(count) && rr.patch_pairs==unsigned(count));
        CHECK(rr.cold_pairs==unsigned(bits&D6S_COLD?count:0));
        auto& routes=f.sim.getContactRouting();
        CHECK(f.sim.getTgsStatus().isOk() && routes.getStatus().isOk());
        CHECK(!routes.getSceneFallbackPairCount() && !f.sim.getBulletPreparedContactRowCount());
        CHECK(f.sim.getTgsPreparedRowCount()==1 && f.sim.getBulletPreparedJointRowCount()==3*mixed);
        CHECK(f.sim.getInterleavedIterationCount()==mixed*10);
        D6CReportV2 cache{};OK(history.report(f.w,f.j,&cache,sizeof cache));
        CHECK(cache.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2));
        D6XJointInfoV2 info{};OK(h.info(f.w,f.j,&info,sizeof info));
        CHECK(info.prepare_calls==unsigned(frame) && info.feedback_valid && info.backend==D6X_TGS);
        CHECK(std::abs(info.force[1][1])>1e-6);
        CHECK(routes.getPairBackend(b,floor)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
        CHECK(f.dispatcher.getNumManifolds()==1);
        return rr;
    }
    void stop(){f.stop(floor);}
};
}
