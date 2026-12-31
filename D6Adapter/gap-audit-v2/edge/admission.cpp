// Reuse the public D6O client fixture. Only original FP32 workers here.
#define main previous_cache_program
#include "public.cpp"
#undef main
namespace {
void mask22(FILE* file,unsigned restart,unsigned stored,unsigned permit,unsigned cache,unsigned load){
    const unsigned flags=(restart?D6O_RESTART:0)|(stored?D6O_STORED:0)|(permit?D6O_WARM:0);
    const unsigned options=D6O_FEEDBACK|D6O_SNAPSHOT|(cache?D6O_CACHE:0);
    World x(flags,options);
    for(unsigned frame=0;frame<3;++frame){
        x.change(D6O_FORCE,load?8.f:0.f);OK(x.go());x.read("matrix");
        CHECK(x.stats.completed==1 && x.r.rows_valid && x.r.count==2);
        const bool ready=frame && cache;
        const unsigned pm=ready && permit?3u:0u, vm=restart?pm:0u;
        CHECK(x.a.cache_valid==cache && x.a.had_history==unsigned(ready));
        CHECK(x.a.candidate.count==unsigned(ready?2:0));
        if(cache)CHECK(x.a.admission==(ready?D6_REUSE_READY:D6_REUSE_NO_HISTORY));
        CHECK(x.a.applied[0]==pm && x.a.applied[1]==vm);
        for(unsigned phase=0;phase<2;++phase){
            unsigned nz=x.a.nonzero[phase];
            unsigned mask=x.a.applied[phase];
            CHECK(!(nz&~mask));
            if(!load || !mask)CHECK(nz==0);
            else CHECK(nz==1 || nz==2); // X is loaded and Y has a real zero seed.
        }
        std::fprintf(file,"%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",restart,stored,permit,cache,load,frame,
            unsigned(x.a.candidate.count),x.a.applied[0],x.a.applied[1],x.a.nonzero[0],x.a.nonzero[1]);
        std::fflush(file);
    }
}
void reject22(FILE* file,unsigned rollback,int test){
    World x(warm|(rollback?D6O_ROLLBACK:0));
    x.recover("prime");
    D6OBody other=x.b;other.id=2;other.pose.p.y=10;
    if(test==0)other.mask=1;
    else if(test==1){other.ccd_threshold=.1f;other.ccd_radius=.05f;}
    else {other.flags=D6O_KINEMATIC;other.mass=0;other.inertia={};}
    OK(o.add_body(x.w,&other,sizeof other));x.change(D6O_FORCE);
    D6OState a{},b{},before2{},after2{};
    D6OCHistoryV2 before{},after{};
    OK(o.state(x.w,1,&a,sizeof a));OK(o.state(x.w,2,&before2,sizeof before2));
    OK(c.read(x.w,11,&before,sizeof before));
    auto previous=x.stats;
    int status=x.go(h,1);
    OK(o.state(x.w,1,&b,sizeof b));OK(o.state(x.w,2,&after2,sizeof after2));
    OK(c.read(x.w,11,&after,sizeof after));
    const bool same=!std::memcmp(&a,&b,sizeof a) && !std::memcmp(&before2,&after2,sizeof before2)
        && !std::memcmp(&before,&after,sizeof before) && !std::memcmp(&previous,&x.stats,sizeof previous);
    if(rollback)CHECK(status==D6_SOURCE_REJECTED && same);
    else CHECK(status==D6_OK && x.stats.completed==1 && !same);
    OK(o.remove_body(x.w,2));OK(x.go(h,1));x.read("domain_reentry");
    CHECK(x.r.rows_valid && x.r.cache_valid && x.stats.total==(rollback?3u:4u));
    if(rollback)CHECK(x.r.position_seed_rows==3 && x.r.velocity_seed_rows==3);
    std::fprintf(file,"%u,%d,%d,%d,%llu,%u,%u\n",rollback,test,status,int(same),
        (unsigned long long)x.stats.total,x.r.position_seed_rows,x.r.velocity_seed_rows);
    std::fflush(file);
}
}
int main(int argc,char** argv) try {
    CHECK(argc==5);
    logFile=std::fopen(argv[2],"wx");CHECK(logFile);
    FILE* masks=std::fopen(argv[3],"wx");CHECK(masks);
    FILE* gate=std::fopen(argv[4],"wx");CHECK(gate);
    std::fprintf(logFile,"case,status,flags,options,revision,serial,rows,motion,snapshot,cache,feedback,history,admit,capture,source,active,pos_mask,vel_mask,pos_nonzero,vel_nonzero,broken\n");
    std::fprintf(masks,"restart,stored,world_warm,joint_cache,load,frame,candidates,pos_mask,vel_mask,pos_nonzero,vel_nonzero\n");
    std::fprintf(gate,"rollback,body_case,rc,same,total_after_reentry,pos_mask,vel_mask\n");
    OK(d6x_query(D6X_ABI_V2,sizeof api,&api));OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
    OK(api.extension(session,D6OC_EXT_CACHE,D6X_ABI_V2,sizeof c,&c));
    CHECK(c.history_bytes==sizeof(D6OCHistoryV2));
    for(unsigned r:{0u,1u})for(unsigned s:{0u,1u})for(unsigned p:{0u,1u})
        for(unsigned k:{0u,1u})for(unsigned l:{0u,1u})mask22(masks,r,s,p,k,l);
    for(unsigned rb:{0u,1u})for(int i=0;i<3;++i)reject22(gate,rb,i);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    for(FILE* f:{logFile,masks,gate})CHECK(!std::ferror(f)&&!std::fclose(f));
    std::puts("ORIGINAL PASS 96 cache frames 6 rollback comparisons");return 0;
}catch(const std::exception& e){std::fprintf(stderr,"stage=%s %s\n",action,e.what());return 1;}
