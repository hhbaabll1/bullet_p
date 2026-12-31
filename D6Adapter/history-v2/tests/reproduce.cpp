// Reproduce the actual 20-row scenario from DomainBridgeTest.cpp using
// only the public client. No Bullet or PhysX types are linked into this process.
#include <d6h/history.h>
#include <cstdio>
#include <cmath>
#include <cfloat>
#include <cstring>
#define REQUIRE(x) do{if(!(x)){std::fprintf(stderr,"line %d %s\n",__LINE__,#x);return 1;}}while(0)
#define OK(x) REQUIRE((x)==D6_OK)
int main(int argc,char** argv){
    REQUIRE(argc==3 || argc==4);
    D6XApiV2 api{};D6XOriginalV2 scene{};D6HApiV2 h{};
    D6XHandle module=0,session=0;
    OK(d6h_query(D6H_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,0,&session));
    OK(api.extension(session,D6X_EXT_ORIGINAL,D6H_ABI_V2,sizeof scene,&scene));
    OK(api.extension(session,D6H_EXT_HISTORY,D6H_ABI_V2,sizeof h,&h));
    const unsigned reduce=argc==4 && std::strcmp(argv[3],"--reduce")==0;
    REQUIRE(argc==3 || reduce);
    auto* log=std::fopen(argv[2],"w");REQUIRE(log);
    for(unsigned assembly=0;assembly<=1;++assembly){
        D6HOptions cfg{D6H_ABI_V2,sizeof cfg,D6H_NEWTON,assembly,reduce,1,1,20,
                       1e-6f,0,1e-4f,32*FLT_EPSILON,64*FLT_EPSILON,0};
        D6XHandle w=0;
        D6OWorld world{};D6OBody body{};D6OJoint joint{};
        OK(scene.defaults(&world,sizeof world,&body,sizeof body,&joint,sizeof joint));
        world.position_iterations=world.velocity_iterations=100;
        OK(h.create(session,&world,sizeof world,&cfg,sizeof cfg,&w));
        body.shape=D6O_BOX;body.dimensions={.1f,.1f,.1f};body.id=1;
        body.mass=3;body.inertia={1,2,3};body.group=0;
        OK(scene.add_body(w,&body,sizeof body));
        body.id=2;body.mass=2;body.inertia={2,3,4};
        body.pose.p={.01f,.02f,-.01f};
        body.pose.q={std::sin(.015f),0,0,std::cos(.015f)};
        OK(scene.add_body(w,&body,sizeof body));
        joint.id=12;joint.bodies[0]=1;joint.bodies[1]=2;joint.disable_collision=1;
        auto& p=joint.desc;
        p.angular_limited=7;p.pyramid_enabled=1;p.angular_config=D6_SLERP;p.distance_enabled=1;
        p.twist=p.swing=p.swing1=p.swing2=p.slerp={25,3,1,0,1};
        for(auto& a:p.axis){a.motion=D6_LIMITED;a.lower=a.upper=0;a.drive.stiffness=25;a.drive.damping=3;}
        OK(scene.add_joint(w,&joint,sizeof joint));
        D6OStep step{D6H_ABI_V2,sizeof step,1.f/60,1.f/60,0,0};D6OStats stats{};
        auto code=scene.step(w,&step,sizeof step,&stats,sizeof stats);
        D6HTrace t{};OK(h.trace(w,&t,sizeof t));
        REQUIRE(code==(t.fallbacks?D6Status(D6H_FALLBACK):D6Status(D6_OK)));
        REQUIRE(t.position_phases==1 && t.velocity_phases==1 && t.fallbacks==t.phase[0].failed+t.phase[1].failed);
        for(unsigned k=0;k<2;++k){
            auto& d=t.phase[k];
            REQUIRE(d.full_rows==20 && d.backend_rows<=20 && d.backend_rows>0 && d.calls==1);
            if(reduce){
                REQUIRE(d.backend_rows==(k?20u:17u) && t.pairs_removed==3);
                std::fprintf(log,"shape,%u,%u,%u,%u,%u,%u\n",assembly,k,d.full_rows,d.backend_rows,t.pairs_removed,code);
            }
            for(unsigned i=0;i<d.backend_rows;++i)for(unsigned j=0;j<d.backend_rows;++j){
                D6HCell c{};OK(h.cell(w,k,D6H_BACKEND,i,j,&c,sizeof c));
                std::fprintf(log,"matrix,%u,%u,%u,%u,%.9g,%.9g,%.9g,%.9g,%.9g\n",
                             assembly,k,i,j,c.a,c.rhs,c.lower,c.upper,c.seed);
            }
            std::fprintf(log,"status,%u,%u,%u,%d,%d,%.9g,%.9g,%.9g\n",
                         assembly,k,d.solver_status==1?1u:0u,d.newton_status,d.newton_iterations,
                         d.initial_residual,d.newton_residual,d.threshold);
        }
        std::fprintf(log,"fallback,%u,%u\n",assembly,t.fallbacks);
        OK(scene.destroy(w));
    }
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    REQUIRE(std::fclose(log)==0);
}
