// Independent consumer of the public D6Z step. The other body has no D6 rows.
#define main rhs_example_main
#include "free.cpp"
#undef main
#include <d6m/host.h>
namespace {
D6WHostV2 warm{};
D6CHostV2 cache{};
void checkPath(int k, int sign, unsigned policy){
    const bool source=policy==D6J_SOURCE32;
    const int freeAxis=(k+1)%3;
    btVector3 start=zero,vel=zero;
    start[freeAxis]=sign*128.;vel[freeAxis]=sign/2048.;
    vel[k]=1;
    Scene w(start,vel,zero);
    w.attach(0,k,policy);
    btRigidBody freeBody(1,nullptr,&w.shape,btVector3(1,1,1));
    freeBody.setFlags(0);freeBody.setActivationState(DISABLE_DEACTIVATION);
    freeBody.setCenterOfMassTransform(w.body.getCenterOfMassTransform());
    vel[k]=0;freeBody.setLinearVelocity(vel);w.sim.addRigidBody(&freeBody,0,0);
    D6COptionsV2 c{D6C_ABI_V2,sizeof c,7,
        D6_REUSE_ALLOW_MOVING|D6_REUSE_ALLOW_MIXED|D6_REUSE_ALLOW_MOVING_MIXED};
    OK(warm.configure(w.w,w.joint[0],&c,sizeof c));
    D6TOptionsV2 opts{D6T_ABI_V2,sizeof opts,4,1,D6T_WARM,0};
    D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,1./128};
    auto step=[&](unsigned mode){
        return spatial.step(w.w,&opts,sizeof opts,&tick,sizeof tick,mode);
    };
    auto refuse=[&](unsigned flags){
        const auto p=w.body.getCenterOfMassTransform();
        const auto v=w.body.getLinearVelocity();
        opts.flags=flags;
        CHECK(step(D6Z_ISLAND32)==D6_UNSUPPORTED);
        CHECK(w.completed()==0 && w.body.getCenterOfMassTransform()==p && w.body.getLinearVelocity()==v);
        ++denied;
    };
    if(source){
        refuse(D6T_NATIVE);
        refuse(D6T_CONTACTS|D6T_NATIVE);
        refuse(D6T_INTERLEAVED|D6T_NATIVE);
        w.body.setCcdMotionThreshold(.1);refuse(0);w.body.setCcdMotionThreshold(0);
    }else refuse(0);
    opts.flags=D6T_WARM;
    const unsigned mode=source?D6Z_ISLAND32:D6Z_RELATIVE64;
    int n=0,hit=0;
    double witness=0;
    for(int j=0;j<32;++j){
        tick={D6X_ABI_V2,sizeof tick,1,0,1./128};
        OK(step(mode));++n;
        D6ZInfoV2 z{};OK(spatial.read(w.w,w.joint[0],&z,sizeof z));
        CHECK(z.mode==mode && z.completed==unsigned(n) && z.position_bytes==(source?4:8));
        D6VTraceV2 p{};OK(motion.read(w.w,w.joint[0],&p,sizeof p));
        CHECK(p.body[1].valid && p.body[1].bytes==(source?4:8));
        if(!j)witness=std::abs(p.paired.phase.rows[0].position_total);
        D6CReportV2 rpt{};OK(cache.report(w.w,w.joint[0],&rpt,sizeof rpt));
        hit+=rpt.admission==D6_REUSE_READY;
    }
    CHECK(hit>0 && witness>0);
    tick={D6X_ABI_V2,sizeof tick,4,0,1./128};
    for(int j=0;j<120;++j){OK(step(mode));n+=4;}
    const double x=start[freeAxis],d=vel[freeAxis]*n/128;
    CHECK(w.completed()==512);
    CHECK(freeBody.getCenterOfMassPosition()[freeAxis]==x+d);
    CHECK(w.body.getCenterOfMassPosition()[freeAxis]==x+(source?0:d));
    if(source){
        tick={D6X_ABI_V2,sizeof tick,1,0,1./128};
        for(unsigned other:{unsigned(D6Z_RHS32),unsigned(D6Z_ISLAND32)}){
            OK(step(other));++n;
            D6CReportV2 rpt{};OK(cache.report(w.w,w.joint[0],&rpt,sizeof rpt));
            CHECK(rpt.admission==D6_REUSE_SOLVER_POLICY_CHANGED && !rpt.position_seed_rows && !rpt.velocity_seed_rows);
            OK(step(other));++n;
            OK(cache.report(w.w,w.joint[0],&rpt,sizeof rpt));
            CHECK(rpt.admission==D6_REUSE_READY);
        }
    }
    CHECK(w.completed()==unsigned(n));
    std::fprintf(csv,"%d,%d,%u,%u,%d,%d,%.17g,%.17g,%.17g\n",k,sign,policy,mode,n,hit,witness,d,source?0:d);
    w.sim.removeRigidBody(&freeBody);w.close();accepted+=n;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3 && sizeof(btScalar)==8);
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
    OK(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof spatial,&spatial));
    OK(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof motion,&motion));
    OK(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof warm,&warm));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"axis,sign,policy,mode,steps,cache_hits,impulse,untouched_dx,endpoint_dx_at_512\n");
    for(int k:{0,1,2})for(int sign:{1,-1})for(unsigned policy:{D6J_SOURCE32,D6J_HOST64,D6J_MIXED64})
        checkPath(k,sign,policy);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(csv)&&!std::fclose(csv));
    CHECK(tests==18 && accepted==9240 && denied==36);
    std::printf("ISLAND PASS %d paths %d substeps %d denials\n",tests,accepted,denied);
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"ISLAND FAIL %s\n",e.what());return 1;}
