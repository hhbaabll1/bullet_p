// The application owns this one host world. The provider owns no Bullet object.
#include <d6x/host.hpp>
#include <d6b/host.h>
#include <btBulletDynamicsCommon.h>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#define REQUIRE(x) do{if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
#define OK(x) REQUIRE((x)==D6_OK)
int main(int argc,char** argv) {
    REQUIRE(argc==3 && (!std::strcmp(argv[2],"1") || !std::strcmp(argv[2],"2")));
    D6XApiV2 api{};D6XHostV2 host{};D6BHostV2 hooks{};
    D6XHandle module=0,session=0,world=0,body=0,joint=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6B_EXT_HOST,D6X_ABI_V2,sizeof hooks,&hooks));
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    btRigidBody b(1,nullptr,&shape,btVector3(1,1,1));
    d6x::World sim(&dispatcher,&broad,&cfg);
    OK(sim.bind(world));sim.setGravity(btVector3(0,0,0));sim.addRigidBody(&b,1,0);
    OK(sim.track(b,body));
    D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
    D6XJointV2 d{};
    d.version=D6X_ABI_V2;d.size=sizeof d;d.id=100;
    d.backend=argv[2][0]=='1'?D6X_PGS:D6X_TGS;d.bodies[1]=body;
    d.frame_space[0]=D6X_FRAME_WORLD;d.frame_space[1]=D6X_FRAME_COM;
    d.actor_in_com[0]=d.actor_in_com[1]=d6::identityPose();
    d.desc=input.desc;d.desc.extended_limits=1;
    d.desc.axis[0].drive={0,128,8,0,1};d.desc.axis[0].target_velocity=8;
    OK(hooks.create_source(session,world,&d,sizeof d,&joint));
    D6BPairV2 seed{D6X_ABI_V2,sizeof seed,{{0,0,0,1},{0,0,0,1}}};
    OK(hooks.set_pair(world,joint,&seed,sizeof seed));
    D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,1./128};
    OK(host.step(world,&step,sizeof step));
    D6BSampleV2 result{};
    OK(hooks.sample(world,joint,D6X_LAST_BATCH,&result,sizeof result));
    REQUIRE(result.batch.count==1 && result.batch.rows[0].kind==D6_ROW_DRIVE);
    REQUIRE(btFabs(b.getLinearVelocity().x()-btScalar(1./16))<1e-6);
    std::printf("backend=%u scalar_bytes=%zu rows=%u vx=%.9g\n",d.backend,sizeof(btScalar),result.batch.count,double(b.getLinearVelocity().x()));
    OK(host.destroy(world,joint));OK(sim.untrack(body));sim.removeRigidBody(&b);OK(sim.unbind());
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
}
