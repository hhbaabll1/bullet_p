#include <d6x/original.h>
#include <thread>
#include <initializer_list>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <cstdlib>
#define CHECK(x) do{if(!(x)){std::fprintf(stderr,"failed at %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
#define OK(x) CHECK((x)==D6_OK)
int main(int argc,char** argv){
    D6XApiV2 a{};
    OK(d6x_query(D6X_ABI_V2,sizeof a,&a));
    D6XHandle m=0,s=0,w=0;
    OK(a.open(argv[1],std::strlen(argv[1]),&m));
    OK(a.acquire(m,0,&s));
    D6XOriginalV2 o{};
    OK(a.extension(s,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
    D6OWorld cfg{};
    D6OBody b{};
    D6OJoint j{};
    OK(o.defaults(&cfg,sizeof cfg,&b,sizeof b,&j,sizeof j));
    const bool fault=argc==3;
    cfg.flags=D6O_WARM|D6O_RESTART|D6O_STORED|(fault?D6O_ROLLBACK:0);
    OK(o.create(s,&cfg,sizeof cfg,&w));
    b.id=1;
    OK(o.add_body(w,&b,sizeof b));
    j.id=11;j.bodies[1]=1;j.options=D6O_FEEDBACK|D6O_SNAPSHOT|D6O_CACHE;
    j.desc.axis[0].motion=D6_LOCKED;
    if(fault) j.break_force=.001f;
    OK(o.add_joint(w,&j,sizeof j));
    constexpr float h=.03125f;
    D6OStep step{D6X_ABI_V2,sizeof step,h,h,1,0};
    D6OStats stats{};
    D6OResult result{};
    D6OState state{};
    D6OChange change{};
    change.version=D6X_ABI_V2;change.size=sizeof change;change.id=1;change.action=D6O_FORCE;
    change.linear={8,4,0};change.angular={0,0,2};
    std::thread wrong([&](){CHECK(o.state(w,1,&state,sizeof state)==D6X_STALE);});
    wrong.join();
    auto go=[&](){return o.step(w,&step,sizeof step,&stats,sizeof stats);};
    auto inspect=[&](){OK(o.state(w,1,&state,sizeof state));OK(o.result(w,11,&result,sizeof result));};
    OK(o.change(w,&change,sizeof change));
    if(fault){
        inspect();
        auto old=state;
        step.dt=2*h;step.max_substeps=2;
        stats.total=734;
        CHECK(go()==D6_SOURCE_REJECTED && stats.total==734);
        char text[384]{};
        OK(o.last_error(w,text,sizeof text));
        CHECK(std::strstr(text,"second post-tick"));
        inspect();
        CHECK(!std::memcmp(&old,&state,sizeof old));
        CHECK(!result.broken && !result.event_valid && result.enabled);
        CHECK(!result.feedback_valid&&!result.cache_valid&&!result.snapshot_valid&&!result.rows_valid);
        step.dt=h;step.max_substeps=1;
        OK(go());inspect();
        CHECK(stats.completed==1 && stats.total==1 && stats.position_phases==1 && stats.velocity_phases==1);
        CHECK(result.broken && result.event_valid && !result.position_seed_rows);
        std::puts("PASS actual post-tick failure 2/2, world rollback, loads, break latch, candidate invalidation and retry");
    }else{
        step.dt=0;OK(go());inspect();
        CHECK(stats.total==0 && !stats.completed && !result.rows_valid && state.force.x==0);
        step.dt=h/2;OK(go());CHECK(!stats.completed);
        for(auto d:{-h,NAN,INFINITY}) {step.dt=d;CHECK(go()==D6_INVALID);}
        step.dt=h/2;step.fixed_dt=0;CHECK(go()==D6_INVALID);
        step.fixed_dt=h;step.max_substeps=-1;CHECK(go()==D6_INVALID);
        step.max_substeps=1;
        OK(o.change(w,&change,sizeof change));OK(go());inspect();
        CHECK(stats.completed==1&&stats.total==1&&result.feedback_valid);
        step.dt=4*h;step.max_substeps=2;OK(go());inspect();
        CHECK(stats.requested==4 && stats.completed==2 && stats.total==3);
        step.dt=h;step.fixed_dt=NAN;step.max_substeps=0;OK(go());
        CHECK(stats.completed==1&&stats.total==4);
        auto bad=cfg;bad.position_iterations=0;
        CHECK(o.configure(w,&bad,sizeof bad)==D6_INVALID);
        bad=cfg;bad.flags=1u<<31;
        CHECK(o.configure(w,&bad,sizeof bad)==D6_INVALID);
        bad=cfg;bad.split_impulse=1;
        OK(o.configure(w,&bad,sizeof bad));CHECK(go()==D6_SOURCE_REJECTED);
        OK(o.configure(w,&cfg,sizeof cfg));OK(go());
        change.action=D6O_MASS;change.mass=2;change.inertia={2,3,4};
        OK(o.change(w,&change,sizeof change));inspect();
        CHECK(state.inverse_mass==.5f && state.inverse_inertia.z==.25f);
        change.action=D6O_IMPULSE;change.linear={0,2,0};change.angular={0,0,4};
        auto vy=state.linear.y,wz=state.angular.z;
        OK(o.change(w,&change,sizeof change));inspect();
        CHECK(state.linear.y==vy+1 && state.angular.z==wz+1);
        std::puts("PASS accumulator, zero, variable, invalid dt, clamped substeps, thread owner, split refusal, inertia and impulses");
    }
    OK(o.destroy(w));OK(a.release(s));OK(a.close(m));OK(a.can_unload());
}
