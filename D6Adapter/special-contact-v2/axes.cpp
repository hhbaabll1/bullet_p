// Loaded PATCH regression. Reuse the real routed D6 and optional P2P fixture.
#define main original_routing_main
#include "routing.cpp"
#undef main
#include <d6s/host.h>

namespace {
int variant56=0;
const char* variants56[]={"plain","unit","ball","floor","both"};
struct Sample56 {
    btVector3 axis[2],velocity,spin;
    btScalar impulse[2];
    int ballSlot;
};
btVector3 map56(const btMatrix3x3& basis,const btVector3& material,const btVector3& axis){
    // Independent expression for sum_i k_i u_i (u_i dot t) in world axes.
    btVector3 v=zero;
    for(int i=0;i<3;++i){
        const auto u=basis.getColumn(i);
        v+=u*(material[i]*u.dot(axis));
    }
    return v;
}
void rotate56(btRigidBody& b,btScalar yaw){
    btTransform pose(btQuaternion(Y,yaw),b.getCenterOfMassPosition());
    b.setCenterOfMassTransform(pose);b.setInterpolationWorldTransform(pose);
}
Sample56 sample56(const Sample56* base){
    const int opt=variant56;
    btBoxShape box(btVector3(8,.5f,8));
    btRigidBody floor(0,nullptr,&box,zero);place(floor,-Y*.5f);
    Rig f(Y*.5f,8,2);
    auto& b=f.body;
    b.setMassProps(2,btVector3(1,2,4));
    rotate56(b,btScalar(.39));rotate56(floor,btScalar(-.28));
    b.updateInertiaTensor();b.setFlags(0);
    const auto ballR=b.getCenterOfMassTransform().getBasis();
    const auto floorR=floor.getCenterOfMassTransform().getBasis();
    const btVector3 ballK(1.65f,1,.58f),floorK(.65f,1,1.4f);
    const bool hasBall=opt==2 || opt==4,hasFloor=opt==3 || opt==4;
    const auto slide=btCollisionObject::CF_ANISOTROPIC_FRICTION;
    if(opt){
        b.setAnisotropicFriction(ballK,slide);floor.setAnisotropicFriction(floorK,slide);
        if(!hasBall)b.setAnisotropicFriction(one,slide);
        if(!hasFloor)floor.setAnisotropicFriction(one,slide);
    }
    CHECK(bool(b.hasAnisotropicFriction(slide))==hasBall);
    CHECK(bool(floor.hasAnisotropicFriction(slide))==hasFloor);
    f.sim.addRigidBody(&floor);
    migrated::patch(f.sim,b,floor,mu);
    auto& routes=f.sim.getContactRouting();
    btPhysXContactSceneShapeSettings shape;
    auto& mat=shape.m_material.m_values;
    mat.m_staticFriction=mat.m_dynamicFriction=mu;
    CHECK(routes.setSceneShapeSettings(floor,shape).isOk());
    b.setFriction(.5f);floor.setFriction(1);
    auto& d=f.d.desc;d.frame[0].p.y=.5f;
    d.axis[0].drive={0,128,24,0,1};d.axis[0].target_velocity=16;
    d.axis[1].drive={0,128,16,0,1};d.axis[1].target_velocity=-16;
    f.start();
    const btVector3 v0(3,-1,2);
    b.setLinearVelocity(v0);b.setAngularVelocity(btVector3(1,-3,2));
    b.applyTorque(btVector3(6,-4,8));frame=1;
    D6SReportV2 report{};
    if(!opt){OK(h.step(f.w,&step,sizeof step));}
    else {OK(d6s_step(&h,f.w,&step,sizeof step,D6S_SLIDE,&report,sizeof report));}
    CHECK(report.slide_patches==unsigned(hasBall||hasFloor));
    CHECK(f.sim.getTgsStatus().isOk() && routes.getStatus().isOk());
    CHECK(!routes.getSceneFallbackPairCount() && !f.sim.getBulletPreparedContactRowCount());
    CHECK(f.sim.getTgsPreparedRowCount()==2 && f.sim.getBulletPreparedJointRowCount()==3*mixed);
    CHECK(f.sim.getInterleavedIterationCount()==10*mixed);
    D6CReportV2 cache{};OK(history.report(f.w,f.j,&cache,sizeof cache));
    CHECK(cache.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2));
    D6XJointInfoV2 info{};OK(h.info(f.w,f.j,&info,sizeof info));
    CHECK(info.prepare_calls==1 && info.feedback_valid && !info.broken && info.backend==D6X_TGS);
    const auto reaction=f.reaction();
    CHECK(std::abs(info.force[1][0]*dt)>1e-4 && (!mixed || reaction.length()>1e-4));
    CHECK(routes.getPairBackend(b,floor)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
    CHECK(f.dispatcher.getNumManifolds()==1 && routes.getPreparedNormalRowCount()==1);
    CHECK(routes.getPreparedFrictionRowCount()==2);
    const auto& m=*f.dispatcher.getManifoldByIndexInternal(0);
    Sample56 s{};s.ballSlot=m.getBody0()==&b?0:1;
    CHECK((s.ballSlot?m.getBody1():m.getBody0())==&b);
    CHECK((s.ballSlot?m.getBody0():m.getBody1())==&floor);
    const auto* scene=routes.getSceneContactFrame(m);
    CHECK(scene && scene->m_input.m_points.size()==1);
    const auto normal=scene->m_input.m_points[0].m_normal;
    const btScalar orientation=s.ballSlot?-1:1;
    CHECK((normal-Y*orientation).length()<1e-5);
    const auto* n=routes.getNormalImpulses(m);
    const auto* t=routes.getFrictionImpulses(m);
    CHECK(n && n->size()==1 && t && t->size()==1);
    const auto& patch=(*t)[0];
    const auto load=(*n)[0].m_impulse;
    CHECK(load>1e-4 && patch.m_patchIndex==(*n)[0].m_patchIndex);
    CHECK(patch.getWorldImpulse().length()>1e-4);
    if(base)CHECK(base->ballSlot==s.ballSlot);
    double maxError=0,reverseGap=0;
    auto apply=[&](int slot,const btVector3& v){
        if(slot==s.ballSlot)return hasBall?map56(ballR,ballK,v):v;
        return hasFloor?map56(floorR,floorK,v):v;
    };
    for(int i=0;i<2;++i){
        s.axis[i]=patch.m_axes[i];s.impulse[i]=patch.m_impulses[i];
        CHECK(std::isfinite(double(s.impulse[i])));
        CHECK(btFabs(normal.dot(s.axis[i]))<1e-4*s.axis[i].length());
        const auto raw=base?base->axis[i]:s.axis[i];
        const auto expected=apply(1,apply(0,raw));
        const auto reversed=apply(0,apply(1,raw));
        const double error=(s.axis[i]-expected).length();
        CHECK(error<1e-5);
        maxError=std::max(maxError,error);
        reverseGap=std::max(reverseGap,double((reversed-expected).length()));
    }
    const double dot=s.axis[0].dot(s.axis[1]);
    if(opt>=2)CHECK(std::abs(dot)>1e-3);
    if(opt==4)CHECK(reverseGap>1e-3);
    s.velocity=b.getLinearVelocity();s.spin=b.getAngularVelocity();
    if(opt==1){
        CHECK(base && s.velocity==base->velocity && s.spin==base->spin);
        for(int i=0;i<2;++i)CHECK(s.axis[i]==base->axis[i] && s.impulse[i]==base->impulse[i]);
    }
    const auto tangent=s.axis[0]*s.impulse[0]+s.axis[1]*s.impulse[1];
    const auto incoming=(tangent+normal*load)*orientation;
    for(int k=0;k<3;++k)NEAR(2*(s.velocity[k]-v0[k]),info.force[1][k]*dt+incoming[k]-reaction[k]);
    std::fprintf(out,"%s,%d,%s,%d,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
        mixed?"3B":"2",native,variants56[opt],s.ballSlot,unsigned(report.slide_patches),
        maxError,reverseGap,dot,double(load),double(s.impulse[0]),double(s.impulse[1]),
        double(info.force[1][0]*dt),double(reaction.length()));
    std::fflush(out);f.stop(floor);return s;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"wx");CHECK(out);
    std::fprintf(out,"route,native,variant,ball_slot,slide_patches,max_axis_error,reverse_gap,axis_dot,normal,lambda0,lambda1,d6_x,si_reaction\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof history,&history));
    for(mixed=0;mixed<2;++mixed)for(native=0;native<2;++native){
        variant56=0;const auto reference=sample56(nullptr);
        for(variant56=1;variant56<5;++variant56)sample56(&reference);
    }
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::puts("AXES PASS cases=20 transformed=12 paired=4");return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"AXES mixed=%d native=%d variant=%d %s\n",mixed,native,variant56,e.what());return 1;
}
