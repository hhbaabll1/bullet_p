// Replay the exact oracle inputs through the public V2 raw path and the new
// seven-family entry. Check whole output bytes, including unused tail slots.
#include <d6b/prep.h>
#include <d6x/api.h>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <cstdlib>
static unsigned cases,rows,empty,full,bad;
#define REQUIRE(x) do{if(!(x)){std::fprintf(stderr,"replay %u line %d %s\n",cases,__LINE__,#x);return 1;}}while(0)
int main(int argc,char** argv){
    REQUIRE(argc==3);
    D6XApiV2 v{}; D6XHandle m=0,s=0;
    REQUIRE(!d6x_host_query(D6X_ABI_V2,sizeof v,&v));
    REQUIRE(!v.open(argv[1],std::strlen(argv[1]),&m)&&!v.acquire(m,D6X_ADVANCED,&s));
    auto* handle=dlopen(argv[1],RTLD_NOW|RTLD_LOCAL);REQUIRE(handle);
    D6BApiV2 b{};
    auto q=reinterpret_cast<D6BQueryFn>(dlsym(handle,D6B_ENTRY));
    REQUIRE(q && !q(D6B_ABI_V2,sizeof b,&b));
    FILE* f=std::fopen(argv[2],"rb");REQUIRE(f);
    D6InputV1 x{};
    while(std::fread(&x,sizeof x,1,f)){
        ++cases;D6BatchV1 a,c;std::memset(&a,0xa5,sizeof a);c=a;
        const D6BatchV1 untouched=a;
        auto rc=v.prepare(s,&x,sizeof x,&a,sizeof a,20);
        auto raw=b.prepare(D6B_D6_DRIVE,0,&x,sizeof x,&c,sizeof c,20);
        REQUIRE((rc==0)==(raw==0) && !std::memcmp(&a,&c,sizeof a));
        if(rc){REQUIRE(!std::memcmp(&a,&untouched,sizeof a));++bad;continue;}
        rows+=a.count;empty+=a.count==0;full+=a.count==20;
        c=untouched;
        REQUIRE(!v.prepare(s,&x,sizeof x,&c,sizeof c,a.count)&&!std::memcmp(&a,&c,sizeof a));
        if(a.count){
            c=untouched;
            REQUIRE(v.prepare(s,&x,sizeof x,&c,sizeof c,a.count-1)==D6_CAPACITY && !std::memcmp(&c,&untouched,sizeof c));
        }
    }
    REQUIRE(std::feof(f)&&std::ftell(f)==long(sizeof x*cases)&&!std::fclose(f));
    REQUIRE(!dlclose(handle)&&!v.release(s)&&!v.close(m)&&!v.can_unload());
    REQUIRE(cases==7696 && rows==51319 && bad==17 && empty==48 && full==10);
    std::printf("PASS V2 replay bytes=%d inputs=%u rows=%u zero=%u full=%u invalid=%u differences=0\n",D6_HOST_BYTES,cases,rows,empty,full,bad);
}
