#include <d6x/library.h>
#include <cstdio>
#include <atomic>
#include <thread>
#include <vector>
#include <string>

#define TEST(x) do {if(!(x)) {std::fprintf(stderr,"%d %s\n",__LINE__,#x);return 1;}}while(0)
int main(int argc,char** argv){
    TEST(argc==5);
    D6XLibrary lib{};
    TEST(d6x_library_open(&lib,argv[2])==D6_ENTRY_MISSING && !lib.mapping);
    TEST(d6x_library_open(&lib,argv[1])==D6_OK);
    TEST(d6x_library_open(&lib,argv[1])==D6_BUSY);
    auto& a=lib.api;
    auto* real=dlopen(argv[2],RTLD_NOW|RTLD_LOCAL);
    auto* shim=dlopen(argv[3],RTLD_NOW|RTLD_LOCAL);
    TEST(real&&shim);
    auto query=reinterpret_cast<D6QueryFn>(dlsym(real,D6PREP_ENTRY));
    auto arm=reinterpret_cast<void(*)(const D6PrepApiV1*,unsigned,unsigned)>(dlsym(shim,"d6test_arm"));
    D6PrepApiV1 v1{};
    TEST(arm&&query&&query(D6PREP_ABI_V1,sizeof v1,&v1)==D6_OK);
    arm(&v1,0,0);
    D6XHandle m=0,s=0;
    for(int i=1;i<=6;++i){
        auto path=std::string(argv[4])+"/libfixture"+std::to_string(i)+".so";
        TEST(a.open(path.c_str(),path.size(),&m)==D6_ABI_MISMATCH && !m);
    }
    TEST(a.open(argv[3],strlen(argv[3]),&m)==D6_OK);
    TEST(d6x_library_close(&lib)==D6_BUSY && lib.mapping);
    TEST(a.acquire(m,0,&s)==D6_OK);
    TEST(d6x_library_close(&lib)==D6_BUSY && lib.mapping);
    D6InputV1 x{};TEST(a.defaults(s,&x,sizeof x)==D6_OK);
    x.desc.axis[0].motion=D6_LOCKED;
    for(unsigned mode=1;mode<=5;++mode){
        D6BatchV1 y;memset(&y,0x5a,sizeof y);
        unsigned char saved[sizeof y];memcpy(saved,&y,sizeof y);
        arm(nullptr,1,mode);
        const D6Status codes[]={0,D6_SOURCE_REJECTED,D6_UNSUPPORTED,D6_INVALID,D6_CAPACITY,D6_ABI_MISMATCH};
        TEST(a.prepare(s,&x,sizeof x,&y,sizeof y,1)==codes[mode] && !memcmp(saved,&y,sizeof y));
        TEST(a.prepare(s,&x,sizeof x,&y,sizeof y,1)==D6_OK && y.count==1);
    }
    TEST(a.release(s)==D6_OK&&a.close(m)==D6_OK);
    TEST(dlclose(shim)==0&&dlclose(real)==0);
    TEST(a.open(argv[2],strlen(argv[2]),&m)==D6_OK);
    std::atomic<int> faults{0};
    std::vector<std::thread> pool;
    for(int i=0;i<4;++i)pool.emplace_back([&](){
        for(int k=0;k<100;++k){
            D6XHandle ticket{};
            D6BatchV1 b{};
            if(a.acquire(m,0,&ticket)!=D6_OK || a.prepare(ticket,&x,sizeof x,&b,sizeof b,1)!=D6_OK ||
               b.count!=1 || a.release(ticket)!=D6_OK || a.release(ticket)!=D6X_STALE)++faults;
        }
    });
    for(auto& t:pool)t.join();
    TEST(!faults && a.close(m)==D6_OK);
    TEST(d6x_library_close(&lib)==D6_OK && !lib.mapping && !lib.api.open);
    TEST(d6x_library_close(&lib)==D6_NOT_LOADED);
    TEST(d6x_library_open(&lib,argv[1])==D6_OK);
    TEST(lib.api.close(m)==D6X_STALE);
    TEST(d6x_library_close(&lib)==D6_OK);
    std::puts("PASS load gate, 6 rejected ABI fixtures, 5 failures and retry, 400 session lifetimes");
}
