#include <d6x/original.h>
#include "trial.hpp"
namespace trial {
using H=D6XHandle;
D6XApiV2 api{};D6XOriginalV2 o{};H module=0,session=0;
#define OK(x) do{D6Status rc=(x);if(rc!=D6_OK)throw std::runtime_error(std::string(#x)+" "+std::to_string(rc));}while(0)
struct Worker{
    H w=0;
    D6OChange force{};D6OStats stats{};
    D6OStep step{D6X_ABI_V2,sizeof step,dt,dt,1,0};
    bool warm,restart;
    Worker(const char* name,int k):warm(std::strcmp(name,"plain")!=0),restart(!std::strcmp(name,"restart")){
        D6OWorld world{};D6OBody b{};D6OJoint j{};
        OK(o.defaults(&world,sizeof world,&b,sizeof b,&j,sizeof j));
        world.position_iterations=world.velocity_iterations=k;
        world.flags=D6O_ISLANDS;
        if(warm)world.flags|=D6O_WARM;
        if(restart)world.flags|=D6O_RESTART;
        OK(o.create(session,&world,sizeof world,&w));
        b.group=b.mask=0;
        for(int i=0;i<=n;++i){
            b.id=i+1;b.mass=i?1:0;b.flags=i?D6O_NEVER_SLEEP:0;
            b.inertia=i?D6Vec3{1,1,1}:D6Vec3{};
            OK(o.add_body(w,&b,sizeof b));
        }
        j.disable_collision=1;j.options=D6O_FEEDBACK;
        if(warm)j.options|=D6O_CACHE;
        j.desc.axis[0].motion=D6_LOCKED;j.desc.preprocessing=D6_PRE_LEGACY;
        for(int i=0;i<n;++i){
            j.id=i+1;j.bodies[0]=i+1;j.bodies[1]=i+2;
            OK(o.add_joint(w,&j,sizeof j));
        }
        force.version=D6X_ABI_V2;force.size=sizeof force;force.id=n+1;force.action=D6O_FORCE;
    }
    ~Worker(){if(o.destroy(w)!=D6_OK)std::abort();}
    void tick(int i){
        force.linear.x=load(i);
        OK(o.change(w,&force,sizeof force));
        OK(o.step(w,&step,sizeof step,&stats,sizeof stats));
    }
    void sample(Metrics& m){
        for(int i=0;i<=n;++i){
            D6OState s{};OK(o.state(w,i+1,&s,sizeof s));auto p=s.pose.p,v=s.linear,a=s.angular;
            m.put(i,p.x,v.x,p.y||p.z||v.y||v.z||a.x||a.y||a.z);
        }
    }
    void verify(){
        expect(stats.position_phases==1&&stats.velocity_phases==1&&stats.completed==1&&stats.total==pre+frames&&!stats.manifolds,"IPC phases");
        for(int i=1;i<=n;++i){
            D6OResult s{};OK(o.result(w,i,&s,sizeof s));
            expect(s.count==1&&s.source_count==1&&s.source[0].kind==D6_ROW_LINEAR_LOCK&&s.source[0].axis==0&&
                   s.feedback_valid&&s.feedback.substep==pre+frames&&!s.broken,"IPC row or feedback");
            if(warm)expect(s.cache_valid&&s.position_seed_rows==1&&s.velocity_seed_rows==unsigned(restart),"IPC cache");
        }
    }
};
}
int main(int argc,char**argv)try{
    using namespace trial;
    if(argc!=4)return 2;
    OK(d6x_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[3],std::strlen(argv[3]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
    run<Worker>(argv[1],std::atoi(argv[2]));
    OK(api.release(session));OK(api.close(module));return 0;
}catch(const std::exception& e){std::fprintf(stderr,"IPC %s\n",e.what());return 1;}
