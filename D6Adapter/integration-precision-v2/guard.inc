#include <cfenv>
int main(int argc,char** argv) try {
    CHECK(argc==3);
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof legacy,&legacy));
    OK(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof phased,&phased));
    D6WHostV2 warm{};D6CHostV2 cache{};D6KHostV2 k{};
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof warm,&warm));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    CHECK(phased.version==D6V_ABI_V2 && phased.trace_bytes==sizeof(D6VTraceV2) && phased.scalar_bytes==sizeof(btScalar));
    out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"width,policy,shared,completed,seed,legacy,restored\n");
    for(unsigned p:{1u,2u,3u}){
        if(sizeof(btScalar)==4 && p!=1)continue;
        Scene s("precision");
        auto& d=s.desc;d.desc.axis[0].motion=D6_LOCKED;
        D6TOptionsV2 o{D6T_ABI_V2,sizeof o,2,2,D6T_RESTART|D6T_WARM,0};
        D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,dt};
        auto advance=[&](){return phased.step(s.w,&o,sizeof o,&tick,sizeof tick);};
        D6VTraceV2 h{};
        auto read=[&](){return phased.read(s.w,s.j,&h,sizeof h);};
        OK(k.create(session,s.w,&d,sizeof d,0,&s.j));
        CHECK(advance()==D6_UNSUPPORTED);
        OK(host.destroy(s.w,s.j));s.j=0;
        OK(rows.create(session,s.w,&d,sizeof d,0,p,&s.j));
        CHECK(read()==D6X_NO_SAMPLE);
        CHECK(phased.read(s.w,s.j,&h,sizeof h-1)==D6_BUFFER_SIZE);
        CHECK(phased.step(s.w,&o,sizeof o-1,&tick,sizeof tick)==D6_BUFFER_SIZE);
        D6COptionsV2 c{D6C_ABI_V2,sizeof c,D6C_SNAPSHOT|D6C_CACHE|D6C_APPLY,0};
        OK(cache.configure(s.w,s.j,&c,sizeof c));
        CHECK(advance()==D6_UNSUPPORTED);
        OK(warm.configure(s.w,s.j,&c,sizeof c));
        s.body.setLinearVelocity(btVector3(.5,0,0));
        CHECK(!std::fesetround(FE_UPWARD));
        auto rc=advance();
        CHECK(std::fegetround()==FE_UPWARD);
        CHECK(!std::fesetround(FE_TONEAREST));
        CHECK(rc==D6X_RANGE && s.body.getLinearVelocity().x()==.5);
        OK(advance());OK(read());
        CHECK(h.paired.phase.completed==1 && !h.paired.phase.position_seed_rows);
        OK(advance());OK(read());
        CHECK(h.paired.phase.completed==2 && h.paired.phase.position_seed_rows && h.paired.phase.velocity_seed_rows);
        const auto seeds=h.paired.phase.velocity_seed_rows;
        OK(legacy.step(s.w,&o,sizeof o,&tick,sizeof tick));
        CHECK(read()==D6X_NO_SAMPLE);
        D6TTraceV2 tr{};OK(legacy.read(s.w,s.j,&tr,sizeof tr));
        CHECK(tr.completed==3 && !tr.position_seed_rows && !tr.velocity_seed_rows);
        OK(advance());OK(read());
        CHECK(h.paired.phase.completed==4 && !h.paired.phase.position_seed_rows && !h.paired.phase.velocity_seed_rows);
        H b=0;d.id++;d.desc.axis[0].motion=D6_FREE;d.desc.axis[1].motion=D6_LOCKED;
        OK(rows.create(session,s.w,&d,sizeof d,0,sizeof(btScalar)==8?D6J_HOST64:D6J_SOURCE32,&b));
        const btScalar low=btScalar(.5+std::ldexp(1.,-32));
        s.body.setLinearVelocity(btVector3(0,0,low));
        OK(advance());OK(read());
        CHECK(h.body[0].bytes==sizeof(btScalar) && s.body.getLinearVelocity().z()==low);
        std::fprintf(out,"%zu,%u,%u,%llu,%u,%u,%u\n",sizeof(btScalar),p,h.body[0].bytes,
                     (unsigned long long)h.paired.phase.completed,seeds,tr.velocity_seed_rows,h.paired.phase.velocity_seed_rows);
        OK(host.destroy(s.w,b));
    }
    CHECK(!std::ferror(out) && !std::fclose(out));
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    std::printf("PRECISION SWITCH PASS host=%zu\n",sizeof(btScalar));return 0;
}catch(const std::exception& e){std::fprintf(stderr,"guard %s\n",e.what());return 1;}
