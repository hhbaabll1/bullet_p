#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <sys/resource.h>

// The frozen cost_common.hpp sweep at a single budget, with an additional
// independent per-frame replay. No state reads in either timing interval.
namespace trial {
using Clock=std::chrono::steady_clock;
constexpr int n=8,pre=8,frames=32,repeats=5;
constexpr float dt=1.f/128;
inline void expect(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
inline int load(int i){return (i/8)%2?-16:16;}
struct Metrics{
    double x=0,gap=0,v=0;
    std::array<double,2*n> last{};
    uint64_t hash=14695981039346656037ull;
    void put(int i,double pos,double vel,bool off){
        expect(!off&&std::isfinite(pos)&&std::isfinite(vel),"non-finite or off-axis");
        if(!i){expect(pos==0&&vel==0,"base moved");return;}
        double prev=i==1?0:last[2*(i-2)];
        x=std::max(x,std::abs(pos));gap=std::max(gap,std::abs(pos-prev));v=std::max(v,std::abs(vel));
        last[2*i-2]=pos;last[2*i-1]=vel;
        for(double a:{pos,vel}){
            uint64_t bits=0;if(a)std::memcpy(&bits,&a,sizeof bits);
            hash=(hash^bits)*1099511628211ull;
        }
    }
};
template<class Scene> void bodies(Scene& scene,Metrics& m){
    for(int i=0;i<=n;++i){
        const auto& b=*scene.bodies[i];
        const auto& p=b.getCenterOfMassPosition();const auto& v=b.getLinearVelocity();
        m.put(i,p.x(),v.x(),p.y()!=0||p.z()!=0||v.y()!=0||v.z()!=0||!b.getAngularVelocity().isZero());
    }
}
inline long rss(){
    FILE* f=std::fopen("/proc/self/status","r");
    expect(f,"cannot read proc status");char line[256];long kb=0;
    while(std::fgets(line,sizeof line,f))if(std::sscanf(line,"VmHWM: %ld",&kb)==1)break;
    std::fclose(f);expect(kb>0,"missing RSS");return kb;
}
using Duration=std::chrono::duration<double,std::micro>;
template<class T> void run(const char* name,int k){
    expect(k>=4&&k<=128&&(k&(k-1))==0,"budget");
    Metrics expected;
    {
        T scene(name,k);
        for(int i=0;i<pre+frames;++i){scene.tick(i);scene.sample(expected);}
        scene.verify();
    }
    std::array<double,repeats> times{};
    std::array<double,frames> individual{};
    for(int j=0;j<=repeats;++j){
        T scene(name,k);
        for(int i=0;i<pre;++i)scene.tick(i);
        if(j<repeats){
            auto start=Clock::now();
            for(int i=pre;i<pre+frames;++i)scene.tick(i);
            times[j]=Duration(Clock::now()-start).count()/frames;
        }else{
            for(int i=pre;i<pre+frames;++i){
                auto start=Clock::now();scene.tick(i);
                individual[i-pre]=Duration(Clock::now()-start).count();
            }
        }
        scene.verify();Metrics observed;scene.sample(observed);
        expect(observed.last==expected.last,"terminal values changed between replays");
    }
    rusage ru{};expect(!getrusage(RUSAGE_CHILDREN,&ru),"child peak RSS");
    std::printf("%s,%d,%.17g,%.17g,%.17g,%.17g,%016llx,%ld,%ld",name,k,expected.x,expected.v,
                expected.gap,expected.last[2*n-2],(unsigned long long)expected.hash,rss(),ru.ru_maxrss);
    for(double t:times)std::printf(",%.9f",t);
    for(double t:individual)std::printf(",%.9f",t);
    std::puts("");
}
}
