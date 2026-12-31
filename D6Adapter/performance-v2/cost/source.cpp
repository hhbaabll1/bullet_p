#include "trial.hpp"
// Original definition, unchanged. Only replace its benchmark entry point.
#define main upstream_sweep
#include "source_cost.cpp"
#undef main
namespace trial {
static_assert(cost::joints==n&&cost::pre==pre&&cost::frames==frames&&cost::repeats==repeats&&cost::dt==dt,"frozen protocol changed");
struct Driver {
    Original world;
    Driver(const char* name,int k):world(k,!std::strcmp(name,"plain")?0:!std::strcmp(name,"warm")?1:2){}
    void tick(int i){cost::advance(world,i);}
    void sample(Metrics& m){bodies(world,m);}
    void verify(){world.validate(pre+frames);}
};
}
int main(int argc,char** argv)try{
    if(argc!=3)return 2;
    trial::run<trial::Driver>(argv[1],std::atoi(argv[2]));return 0;
}catch(const std::exception& e){std::fprintf(stderr,"direct %s\n",e.what());return 1;}
