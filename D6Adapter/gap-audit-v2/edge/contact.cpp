// Intersect the public PATCH extension, retained D6 seeds and request rollback.
// All dynamics are reached through d6s_step, including the failing substep.
#include "scene.hpp"
#include <d6lr/host.h>
#include <vector>
namespace {
D6LHostV2 life22{};
int attempt22,stop22;
const char* checkpoint22="init";
void late22(btDynamicsWorld*,btScalar){
    if(++attempt22==stop22)throw std::runtime_error("end of physical substep");
}
D6CReportV2 cache22(Scene& s){
    D6CReportV2 x{};OK(history.report(s.f.w,s.f.j,&x,sizeof x));return x;
}
D6LStatsV2 stats22(Scene& s){
    D6LStatsV2 v{};OK(life22.stats(s.f.w,&v,sizeof v));return v;
}
D6XJointInfoV2 info22(Scene& s){
    D6XJointInfoV2 v{};OK(h.info(s.f.w,s.f.j,&v,sizeof v));return v;
}
std::vector<D6LSampleV2> records22(Scene& s){
    uint32_t n=0;OK(life22.history(s.f.w,s.f.j,nullptr,sizeof(D6LSampleV2),0,&n));
    std::vector<D6LSampleV2> samples(n);
    OK(life22.history(s.f.w,s.f.j,samples.data(),sizeof(D6LSampleV2),n,&n));
    return samples;
}
void body22(const btRigidBody& a,const btRigidBody& b){
    CHECK(a.getCenterOfMassTransform()==b.getCenterOfMassTransform());
    CHECK(a.getAngularVelocity()==b.getAngularVelocity());
    CHECK(a.getLinearVelocity()==b.getLinearVelocity());
    CHECK(a.getTotalForce()==b.getTotalForce() && a.getTotalTorque()==b.getTotalTorque());
    CHECK(a.getActivationState()==b.getActivationState());
}
void match22(Scene& a,Scene& control,unsigned count){
    body22(a.b,control.b);
    if(mixed)body22(a.f.follower,control.f.follower);
    const auto x=info22(a),y=info22(control);
    CHECK(x.completed==count && x.completed==y.completed);
    CHECK(x.revision==y.revision && x.prepare_calls==y.prepare_calls && !x.broken && !y.broken);
    auto u=records22(a),v=records22(control);
    CHECK(u.size()==2 && v.size()==2);
    CHECK(!std::memcmp(u.data(),v.data(),sizeof(D6LSampleV2)*2));
    CHECK(u[1].sequence==count && u[0].sequence==count-1);
}
struct Row22 {bool reused; unsigned mask; double impulse;};
Row22 tick22(Scene& s,unsigned flags,bool warm){
    D6SReportV2 report{};
    OK(d6s_step(&h,s.f.w,&step,sizeof step,flags,&report,sizeof report));
    CHECK(!report.reason && report.patch_pairs==1 && report.substeps==1);
    CHECK(report.cold_pairs==unsigned(bool(flags&D6S_COLD)));
    auto& w=s.f.sim;auto& routing=w.getContactRouting();
    CHECK(w.getTgsStatus().isOk() && routing.getStatus().isOk());
    CHECK(!routing.getSceneFallbackPairCount() && !w.getBulletPreparedContactRowCount());
    CHECK(w.getTgsPreparedRowCount()==1 && w.getBulletPreparedJointRowCount()==3*mixed);
    CHECK(w.getInterleavedIterationCount()==10*mixed);
    const auto x=info22(s);
    CHECK(x.feedback_valid && x.backend==D6X_TGS && std::abs(x.force[1][1])>1e-6);
    CHECK(s.f.dispatcher.getNumManifolds()==1);
    const auto& m=*s.f.dispatcher.getManifoldByIndexInternal(0);
    const auto* patches=routing.getFrictionImpulses(m);
    const auto* normal=routing.getNormalImpulses(m);
    CHECK(normal && normal->size()==1 && patches && patches->size()==1);
    const double n=(*normal)[0].m_impulse;
    CHECK(n>0 && std::isfinite(n));
    const auto c=cache22(s);
    CHECK(c.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2));
    CHECK(c.had_history==unsigned(warm) && !c.velocity_seed_rows);
    CHECK(c.position_seed_rows==unsigned(warm) && c.nonzero_seed_rows==unsigned(warm));
    return {bool((*patches)[0].m_reusedAnchor),unsigned(c.position_seed_rows),n};
}
void trial22(int fault,unsigned policy){
    checkpoint22="prime";Scene a(mu),control(mu);
    for(Scene* s:{&a,&control}){
        OK(life22.capacity(s->f.w,s->f.j,2));
        D6COptionsV2 opts{D6C_ABI_V2,sizeof opts,D6C_SNAPSHOT|D6C_CACHE|D6C_APPLY,D6_REUSE_ALLOW_MOVING};
        OK(history.configure(s->f.w,s->f.j,&opts,sizeof opts));
        OK(d6r_protect(s->f.w,policy));
        CHECK(!tick22(*s,D6S_SLIDE,false).reused);
        CHECK(tick22(*s,D6S_SLIDE,true).reused);
        CHECK(!tick22(*s,D6S_SLIDE|D6S_COLD,true).reused);
        CHECK(tick22(*s,D6S_SLIDE,true).reused);
    }
    match22(a,control,4);
    const auto previous=records22(a);
    checkpoint22="preflight";
    D6SReportV2 q{};
    CHECK(d6s_step(&h,a.f.w,&step,sizeof step,D6S_ROLLING,&q,sizeof q)==D6_INVALID);
    CHECK(q.reason==D6S_OPTIONS && !q.substeps);
    CHECK(cache22(a).position_seed_rows==1 && !stats22(a).rolled_back);
    checkpoint22="abort";
    auto request=step;request.substeps=4;
    attempt22=0;stop22=fault==0?1:3;
    const unsigned kept=fault==1 && policy==D6LR_SUBSTEP?2:0;
    for(unsigned i=0;i<kept;++i)tick22(control,D6S_SLIDE,true);
    if(!fault)a.floor.setAnisotropicFriction(btVector3(2,1,.5f),btCollisionObject::CF_ANISOTROPIC_FRICTION);
    else a.f.sim.setInternalTickCallback(late22);
    D6SReportV2 diag{};
    int status=d6s_step(&h,a.f.w,&request,sizeof request,fault?D6S_SLIDE:D6S_COLD,&diag,sizeof diag);
    if(!fault)a.floor.setAnisotropicFriction(one,btCollisionObject::CF_ANISOTROPIC_FRICTION);
    else a.f.sim.setInternalTickCallback(nullptr);
    CHECK(status!=D6_OK);
    if(!fault)CHECK(status==D6_UNSUPPORTED && diag.reason==D6S_PERMISSION);
    else CHECK(attempt22==3);
    const unsigned count=4+kept;
    auto st=stats22(a);
    CHECK(st.committed==count && !st.failed && st.rolled_back==unsigned(stop22)-kept);
    CHECK(diag.substeps==unsigned(stop22));
    D6CReportV2 n{};
    CHECK(history.report(a.f.w,a.f.j,&n,sizeof n)==D6X_NO_SAMPLE);
    CHECK(!info22(a).feedback_valid && !info22(a).batch_valid);
    CHECK(!a.f.sim.getConstraintLifecycle().getBreakEvents().size());
    match22(a,control,count);
    if(!kept)CHECK(!std::memcmp(previous.data(),records22(a).data(),2*sizeof(D6LSampleV2)));
    checkpoint22="cold-retry";
    OK(history.clear(control.f.w,control.f.j));
    // Recovery must drop the stale anchor on its own. Only the reference
    // explicitly requests a fresh PATCH and explicitly clears the D6 cache.
    for(unsigned i=0;i<4;++i){
        const unsigned opts=D6S_SLIDE|(i==2?D6S_COLD:0);
        auto v=tick22(a,opts,i!=0);
        auto ref=tick22(control,opts|(i==0?D6S_COLD:0),i!=0);
        CHECK(v.reused==bool(i%2) && v.reused==ref.reused && v.impulse==ref.impulse);
        match22(a,control,count+i+1);
        auto stat=stats22(a);
        CHECK(stat.committed==count+i+1 && stat.rolled_back==st.rolled_back && !stat.failed);
        std::fprintf(out,"%zu,%s,%d,%u,%s,%d,%u,%u,%u,%u,%u,%u,%u,%u,%.17g\n",
            sizeof(btScalar),mixed?"3B":"2",native,policy,fault?"posttick":"permission",status,
            unsigned(diag.reason),unsigned(diag.substeps),unsigned(st.rolled_back),kept,i,
            unsigned(stat.committed),unsigned(v.reused),v.mask,v.impulse);
        std::fflush(out);
    }
    OK(d6r_protect(a.f.w,0));OK(d6r_protect(control.f.w,0));a.stop();control.stop();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"wx");CHECK(out);
    std::fprintf(out,"bytes,route,native,policy,fault,status,reason,attempts,rolled_back,kept,retry,committed,anchor,position_mask,normal\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof history,&history));
    OK(api.extension(session,D6L_EXT_HOST,D6L_ABI_V2,sizeof life22,&life22));
    for(mixed=0;mixed<2;++mixed)for(native=0;native<2;++native)
        for(unsigned mode:{unsigned(D6LR_SUBSTEP),unsigned(D6LR_REQUEST)})
            for(int fail=0;fail<2;++fail)trial22(fail,mode);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out)&&!std::fclose(out));
    std::puts("PATCH PASS 16 protected trials, 64 independent retry comparisons");return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"mixed=%d native=%d stage=%s fault_at=%d %s\n",mixed,native,checkpoint22,stop22,e.what());return 1;
}
