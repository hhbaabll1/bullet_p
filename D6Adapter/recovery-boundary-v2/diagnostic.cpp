// This measures querying the optional view, not disabling native row math.
#define main fixture_main
#include "public.cpp"
#undef main
#include <chrono>
int main(int argc,char** argv)try{
    CHECK(argc==3);OK(d6x_query(D6X_ABI_V2,sizeof api,&api));
    auto missing=std::string(argv[1])+".absent";
    CHECK(api.open(missing.c_str(),missing.size(),&module)!=D6_OK && !module);
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
    auto* out=std::fopen(argv[2],"wx");CHECK(out);
    std::fprintf(out,"trial,options,read,steps,ns_per_step,same\n");
    using Clock=std::chrono::steady_clock;
    for(unsigned flags:{0u,unsigned(all)})for(int trial=0;trial<7;++trial){
        World a(warm,flags),b(warm,flags);
        double ns[2]{};
        for(unsigned run=0;run<2;++run){
            auto read=run^(trial%2);auto& v=read?b:a;
            for(int i=0;i<16;++i)OK(v.go());
            auto start=Clock::now();
            for(int i=0;i<128;++i){
                v.change(D6O_FORCE,i%2?8:-4);OK(v.go());
                if(read){
                    OK(o.result(v.w,11,&v.r,sizeof v.r));
                    CHECK(v.r.rows_valid && v.r.count==2);
                    for(int j=0;j<2;++j){
                        auto& d=v.r.diag[j];
                        CHECK(v.r.origin[j]>=0 && d.response>0 && d.inverse_diagonal>0 &&
                          std::isfinite(d.initial_speed) && std::isfinite(d.position_rhs) &&
                          std::isfinite(d.velocity_rhs) && std::isfinite(d.cfm) &&
                          d.lower<=d.position_impulse && d.position_impulse<=d.upper &&
                          d.lower<=d.velocity_impulse && d.velocity_impulse<=d.upper);
                    }
                }
            }
            ns[read]=std::chrono::duration<double,std::nano>(Clock::now()-start).count()/128.;
            OK(o.state(v.w,1,&v.state,sizeof v.state));OK(o.result(v.w,11,&v.r,sizeof v.r));
        }
        CHECK(!std::memcmp(&a.state,&b.state,sizeof a.state) && !std::memcmp(&a.r,&b.r,sizeof a.r));
        for(int k=0;k<2;++k)std::fprintf(out,"%d,%u,%d,128,%.3f,1\n",trial,flags,k,ns[k]);
    }
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::fclose(out));std::puts("DIAGNOSTIC PASS provider_missing=1 pairs=14");
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return 1;}
