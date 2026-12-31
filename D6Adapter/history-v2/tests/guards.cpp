#include <d6h/history.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>
#include <initializer_list>
#define CHECK(x) do{if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);return 1;}}while(0)
#define OK(x) CHECK((x)==D6_OK)
int main(int argc,char** argv){
    CHECK(argc==2);
    D6XApiV2 api{};D6XOriginalV2 scene{};D6HApiV2 h{};
    D6XHandle module=0,session=0;
    OK(d6h_query(D6H_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,0,&session));
    OK(api.extension(session,D6X_EXT_ORIGINAL,D6H_ABI_V2,sizeof scene,&scene));
    CHECK(api.extension(session,D6H_EXT_HISTORY,0,sizeof h,&h)==D6_ABI_MISMATCH);
    CHECK(api.extension(session,D6H_EXT_HISTORY,D6H_ABI_V2,sizeof h-1,&h)==D6_BUFFER_SIZE);
    OK(api.extension(session,D6H_EXT_HISTORY,D6H_ABI_V2,sizeof h,&h));
    D6OWorld world{};D6OBody body{};D6OJoint joint{};
    OK(scene.defaults(&world,sizeof world,&body,sizeof body,&joint,sizeof joint));
    D6XHandle rejected=999,w[3]={};
    D6HOptions opt{};opt.size=sizeof opt;opt.version=D6H_ABI_V2;
    opt.backend=3;
    CHECK(h.create(session,&world,sizeof world,&opt,sizeof opt,&rejected)==D6_INVALID);
    opt.backend=0;opt.assembly=1;
    CHECK(h.create(session,&world,sizeof world,&opt,sizeof opt,&rejected)==D6_INVALID);
    opt.backend=D6H_NEWTON;opt.custom_newton=1;
    CHECK(h.create(session,&world,sizeof world,&opt,sizeof opt,&rejected)==D6_INVALID && rejected==999);
    opt.custom_newton=0;
    world.position_iterations=world.velocity_iterations=100;
    body.mass=2;body.linear.x=1;body.id=2;
    joint.id=6;joint.bodies[0]=2;joint.desc.axis[0].motion=D6_LOCKED;
    for(int i=0;i<3;++i){
        opt.backend=i;opt.assembly=(i==2);opt.capture=1;
        OK(h.create(session,&world,sizeof world,&opt,sizeof opt,&w[i]));
        OK(scene.add_body(w[i],&body,sizeof body));OK(scene.add_joint(w[i],&joint,sizeof joint));
    }
    CHECK(api.release(session)==D6_BUSY);
    D6Status foreign=0;
    std::thread other([&]{D6HTrace t{};foreign=h.trace(w[1],&t,sizeof t);});other.join();
    CHECK(foreign==D6X_STALE);
    for(int run=0;run<2;++run)for(int i:{2,0,1}){
        D6HTrace t{};D6OStats stats{};
        const float dt=1.f/128;
        D6OStep s{D6H_ABI_V2,sizeof s,2*dt,dt,2,0};
        OK(scene.step(w[i],&s,sizeof s,&stats,sizeof stats));
        OK(h.trace(w[i],&t,sizeof t));
        CHECK(stats.completed==2 && t.position_phases==2 && t.velocity_phases==2 && !t.fallbacks);
        CHECK(t.backend==unsigned(i) && t.fast==unsigned(i==1?2:0) && t.multiply==unsigned(i==2?2:0));
        CHECK(t.phase[0].calls==unsigned(i?2:0) && t.phase[1].calls==unsigned(i?2:0));
        D6OState state{};OK(scene.state(w[i],2,&state,sizeof state));CHECK(std::abs(state.linear.x)<1e-5f);
        D6HCell c{};c.dimension=100;
        CHECK(h.cell(w[i],9,0,0,0,&c,sizeof c)==D6_INVALID && c.dimension==100);
        s.dt=0;
        OK(scene.step(w[i],&s,sizeof s,&stats,sizeof stats));
        OK(h.trace(w[i],&t,sizeof t));
        CHECK(!stats.completed && !t.phase[0].calls && !t.phase[1].calls);
        CHECK(h.cell(w[i],0,0,0,0,&c,sizeof c)==D6H_NO_CALL && c.dimension==100);
    }
    for(auto& id:w)OK(scene.destroy(id));
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    std::puts("HISTORY GUARDS PASS concurrent_worlds=3 ordered_steps=12 no_steps=6");
    return 0;
}
