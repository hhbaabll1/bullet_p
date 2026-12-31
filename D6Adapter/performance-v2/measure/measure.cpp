#include <d6x/api.h>
#include <d6adapter/adapter.hpp>
#include "final_rows.hpp"
#include "final_cases.hpp"
#include <chrono>
#include <cstdio>
#include <cstring>
#include <vector>
#include <dlfcn.h>
#include <sys/resource.h>
using namespace finalcase;
using Clock=std::chrono::steady_clock;
long ns(Clock::time_point t){return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-t).count();}
int main(int argc,char** argv){
    if(argc!=3)return 2;
    auto cold=Clock::now();
    D6XApiV2 api{};
    D6XHandle m=0,h=0;
    if(d6x_host_query(D6X_ABI_V2,sizeof api,&api) ||
       api.open(argv[1],std::strlen(argv[1]),&m) || api.acquire(m,D6X_ADVANCED,&h))return 3;
    auto startup=ns(cold);
    d6::Module mod;d6::Session session;
    if(mod.open(argv[1]) || mod.acquire(session))return 4;
    d6::BulletAdapter adapter(session);
    std::vector<D6InputV1> cases;
    #include "cases.inc"
    if(cases.size()!=238)return 7;
    void* lib=dlopen(argv[1],RTLD_NOW|RTLD_LOCAL);
    D6PrepApiV1 direct{};
    auto query=reinterpret_cast<D6QueryFn>(dlsym(lib,D6PREP_ENTRY));
    if(!lib||!query||query(D6PREP_ABI_V1,sizeof direct,&direct))return 8;
    btPhysX1DConstraint host[D6PREP_MAX_ROWS];
    btPhysXConstraintInvMassScale mass;
    btVector3 off,ca,cb;
    D6BatchV1 b{};
    constexpr auto cap=D6PREP_MAX_ROWS;
    auto run=[&](int mode,const D6InputV1& in,D6BatchV1& a)->D6Status{
        switch(mode){
            case 0:return direct.prepare(&in,sizeof in,&a,sizeof a,cap);
            case 1:return session.prepare(in,a,cap);
            case 2:return api.prepare(h,&in,sizeof in,&a,sizeof a,cap);
            default:return adapter.prepare(in,host,cap,mass,off,ca,cb,a);
        }
    };
    unsigned total=0;
    for(const auto& in:cases){
        if(run(0,in,b))return 9;
        total+=b.count;
        for(int k=1;k<=3;k++){
            D6BatchV1 out{};
            if(run(k,in,out)||std::memcmp(&out,&b,sizeof b))return 10+k;
        }
    }
    if(total!=459)return 15;
    for(int sample=0;sample<5;sample++){
        for(int j=0;j<4;j++){
            int mode=(j+sample+std::atoi(argv[2]))%4;
            for(int i=-8;i<32;i++){
                unsigned count=0;
                auto t=Clock::now();
                for(const auto& in:cases){
                    if(run(mode,in,b))return 17;
                    count+=b.count;
                }
                long elapsed=ns(t);
                if(count!=total)return 18;
                if(i>=0)std::printf("%d,%d,%d,%ld\n",mode,sample,i,elapsed);
            }
        }
    }
    if(api.release(h)||api.close(m)||api.can_unload()||dlclose(lib))return 19;
    rusage u{};getrusage(RUSAGE_SELF,&u);
    std::fprintf(stderr,"%ld,%ld,%zu,%u\n",startup,u.ru_maxrss,cases.size(),total);
}
