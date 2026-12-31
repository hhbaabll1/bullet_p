// D6W predictions and actual TGS seeds through the public D6S entry point.
// Reuse the step-16 sphere/PATCH fixture, but create the joint via D6J.
#define main step17_routing_main
#include "routing.cpp"
#undef main
#include <d6s/host.h>
#include <d6w/host.h>

namespace {
D6JHostV2 precise17{};
D6WHostV2 warm17{};
unsigned policy17=0;
int apply17=0;
void run17(){
    btBoxShape slab(btVector3(8,.5f,8));
    btRigidBody ground(0,nullptr,&slab,zero);
    place(ground,-Y*.5f);
    Rig f(Y*.5f,8,2);
    auto& b=f.body;
    auto& w=f.sim;
    w.addRigidBody(&ground);
    b.setFriction(mu);ground.setFriction(1);
    migrated::patch(w,b,ground,mu);
    auto& d=f.d.desc;
    d.preprocessing=D6_PRE_LEGACY;
    d.frame[0].p.y=.5f;
    d.axis[1].drive={0,128,16,0,1};
    d.axis[1].target_velocity=-16;
    OK(precise17.create(session,f.w,&f.d,sizeof f.d,0,policy17,&f.j));
    if(mixed)OK(d6::addBulletPGS(w,f.link,true));
    D6COptionsV2 o{D6C_ABI_V2,sizeof o,unsigned(D6C_SNAPSHOT|D6C_CACHE|(apply17?D6C_APPLY:0)),D6_REUSE_ALLOW_MOVING};
    OK(warm17.configure(f.w,f.j,&o,sizeof o));
    double previous=0;
    bool shared=false,sliding=false;
    for(frame=0;frame<14;++frame){
        // 0..3 isolate cold anchors from D6 history. In 4..11 the contact
        // remains live while the material changes, then the budget changes.
        const bool cold=frame==2,roll=frame>=4 && frame<10,spin=frame>=6 && frame<10;
        const bool aniso=frame==8 || frame==9;
        const bool materialChange=frame==4 || frame==6 || frame==8 || frame==10;
        const int positions=frame>=12?6:8;
        if(frame==12){
            w.setTgsIterations(positions,2);
            w.getSolverInfo().m_numIterations=positions+2;
        }
        b.setRollingFriction(roll?.125f:0);
        b.setSpinningFriction(spin?.0625f:0);
        // Use stationary material axes so sliding stays in the tangent plane.
        ground.setAnisotropicFriction(aniso?btVector3(2,1,.5f):one,
            int(btCollisionObject::CF_ANISOTROPIC_FRICTION)|int(btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION));
        if(frame==4){
            b.setLinearVelocity(b.getLinearVelocity()+X*2);
            b.setAngularVelocity(btVector3(1,3,-2));
        }
        const btVector3 v=b.getLinearVelocity(),vf=f.follower.getLinearVelocity();
        const unsigned flags=D6S_SLIDE|D6S_TORSION|D6S_ROLLING|(cold?D6S_COLD:0);
        D6SReportV2 rr{};
        OK(d6s_step(&h,f.w,&step,sizeof step,flags,&rr,sizeof rr));
        CHECK(!rr.reason && rr.substeps==1 && rr.patch_pairs==1 && rr.cold_pairs==unsigned(cold));
        CHECK(rr.roll_rows==unsigned(roll?2:0) && rr.spin_rows==unsigned(roll));
        CHECK(rr.slide_patches==unsigned(aniso) && rr.rolling_pairs==unsigned(aniso));
        CHECK(rr.updates==(positions+2)*(rr.roll_rows+rr.spin_rows));
        CHECK((rr.peak_roll>0)==roll && (rr.peak_spin>0)==spin);
        auto& route=w.getContactRouting();
        CHECK(w.getTgsStatus().isOk() && route.getStatus().isOk());
        CHECK(!route.getSceneFallbackPairCount() && !w.getBulletPreparedContactRowCount());
        CHECK(route.getPairBackend(b,ground)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
        CHECK(w.getTgsPreparedRowCount()==1 && w.getBulletPreparedJointRowCount()==3*mixed);
        CHECK(w.getInterleavedIterationCount()==mixed*(positions+2));
        CHECK(route.getPreparedNormalRowCount()==1 && route.getPreparedFrictionRowCount()==2);
        CHECK(f.dispatcher.getNumManifolds()==1);
        const auto& m=*f.dispatcher.getManifoldByIndexInternal(0);
        const auto* n=route.getNormalImpulses(m);
        const auto* t=route.getFrictionImpulses(m);
        CHECK(n && n->size()==1 && t && t->size()==1);
        const auto normal=(*n)[0].m_impulse;
        const auto tangent=(*t)[0].getWorldImpulse()*(m.getBody0()==&b?1:-1);
        const bool anchor=(*t)[0].m_reusedAnchor;
        if(frame<4)CHECK(anchor==(frame==1 || frame==3));
        CHECK(normal>0);sliding|=tangent.length()>1e-6;
        D6XJointInfoV2 info{};OK(h.info(f.w,f.j,&info,sizeof info));
        CHECK(info.prepare_calls==unsigned(frame+1) && info.feedback_valid && !info.broken && info.backend==D6X_TGS);
        NEAR(info.force[1][1]*dt,-16*dt);
        const auto reaction=f.reaction();
        NEAR(b.getLinearVelocity().y()-v.y(),normal+info.force[1][1]*dt-reaction.y());
        NEAR(b.getLinearVelocity().x()-v.x(),tangent.x()-reaction.x());
        if(mixed){
            NEAR((f.follower.getLinearVelocity()-vf-reaction).length(),0);
            shared|=reaction.length()>1e-6;
        }
        D6CReportV2 c{};D6WTraceV2 t17{};
        OK(history.report(f.w,f.j,&c,sizeof c));
        OK(warm17.read(f.w,f.j,&t17,sizeof t17));
        CHECK(c.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2) && c.active_count==1);
        CHECK(c.position_iterations==unsigned(positions) && c.velocity_iterations==2);
        CHECK(t17.policy==policy17 && t17.count==1 && t17.source_count==1 && (t17.phases&D6P_POSITION));
        CHECK(c.admission==t17.admission && c.capture==D6_REUSE_READY && t17.capture==c.capture);
        const bool ready=c.admission==D6_REUSE_READY;
        const bool seeded=apply17 && ready;
        const double seed=t17.seed[0][0],total=t17.active[1][0];
        std::fprintf(out,"%zu,%s,%d,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u,%.17g,%.17g,%.17g,%.17g,%.12g,%.12g,%.12g,%.12g,%.12g\n",
            sizeof(btScalar),mixed?"3B":"2",native,policy17,apply17,frame,positions,int(cold),int(anchor),
            int(roll),int(spin),int(aniso),int(c.had_history),c.admission,c.capture,
            c.position_seed_rows,c.velocity_seed_rows,previous,t17.candidate[0][0],seed,total,
            double(normal),double(tangent.length()),double(reaction.length()),rr.peak_roll,rr.peak_spin);
        std::fflush(out);
        if(!frame)CHECK(c.admission==D6_REUSE_NO_HISTORY && !c.had_history);
        else if(frame==12)CHECK(c.admission==D6_REUSE_SOLVER_POLICY_CHANGED);
        else if(materialChange){
            // The D6 drive is unchanged. Do not impose an extra material veto.
            CHECK(ready || c.admission==D6_REUSE_TOPOLOGY_CHANGED || c.admission==D6_REUSE_SOLVER_POLICY_CHANGED);
        }else CHECK(ready);
        CHECK(std::isfinite(total) && total!=0 && t17.source[1][0]==total);
        if(ready)CHECK(c.had_history && t17.candidate_count==1 && t17.candidate[0][0]==previous);
        CHECK(c.position_seed_rows==unsigned(seeded) && c.nonzero_seed_rows==unsigned(seeded));
        CHECK(t17.position_seed_rows==c.position_seed_rows && !c.velocity_seed_rows && !t17.velocity_seed_rows);
        CHECK(seed==(seeded?previous:0.) && c.seed[0]==seed && !t17.seed[1][0]);
        previous=total;
    }
    CHECK(sliding && (!mixed || shared));
    f.stop(ground);
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"wx");CHECK(out);
    std::fprintf(out,"bytes,route,native,policy,apply,frame,positions,cold,anchor,roll,spin,aniso,had_history,admission,capture,position_mask,velocity_mask,previous,candidate,seed,total,normal,tangent,shared,peak_roll,peak_spin\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof history,&history));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof precise17,&precise17));
    OK(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof warm17,&warm17));
    const unsigned last=sizeof(btScalar)==4?D6J_SOURCE32:D6J_HOST64;
    for(policy17=D6J_SOURCE32;policy17<=last;++policy17)for(mixed=0;mixed<2;++mixed)
        for(native=0;native<2;++native)for(apply17=0;apply17<2;++apply17)run17();
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"route=%s native=%d policy=%u apply=%d frame=%d %s\n",
        mixed?"3B":"2",native,policy17,apply17,frame,e.what());return 1;
}
