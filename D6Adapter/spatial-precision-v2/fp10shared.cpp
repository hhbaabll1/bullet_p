// Route-local integration. A drift of 2^-17 is one quarter ULP at 256 in
// binary32. Neither the source-only nor the host test needs an epsilon.
#include <d6z/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

namespace {
using H=D6XHandle;
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" " #x);}while(0)
#define OK(x) do{const auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::to_string(__LINE__)+" " #x " rc="+std::to_string(rc_));}while(0)
D6XApiV2 api{};
D6XHostV2 host{};
D6JHostV2 rows{};
D6VHostV2 v{};
D6ZHostV2 spatial{};
unsigned mode=0;
H session=0;
FILE* out=nullptr;
unsigned cases=0,checks=0,natives=0,anchors=0;
int axis=0,sign=1;
const char* label="setup";
const btVector3 zero(0,0,0),one(1,1,1);
constexpr double dt=1./128.;
constexpr double speed=1./1024.;
enum Neighbour { Solo,External,Point,Kinematic };

void run(const char* name,Neighbour neighbour,unsigned peerPolicy=0,bool reverse=false){
    label=name;
    const bool native=neighbour==Point,kinematic=neighbour==Kinematic;
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatch(&config);
    btDbvtBroadphase broad;
    btSphereShape shape(.125f);
    btVector3 center=zero,velocity=zero;
    center[axis]=btScalar(sign*256);
    velocity[axis]=btScalar(sign*speed);
    btTransform start=btTransform::getIdentity();
    start.setOrigin(center);
    btDefaultMotionState motion(start);
    btRigidBody body(1,nullptr,&shape,one),spectator(1,nullptr,&shape,one);
    btRigidBody peer(kinematic?0:1,kinematic?&motion:nullptr,&shape,kinematic?zero:one);
    if(kinematic)peer.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
    btPoint2PointConstraint joint(body,peer,zero,zero);
    d6x::World world(&dispatch,&broad,&config);
    H w=0,b=0,p=0,first=0,second=0;
    OK(world.bind(w));world.setGravity(zero);
    auto& si=world.getSolverInfo();
    si.m_solverMode=0;si.m_numIterations=4;
    si.m_splitImpulse=false;si.m_leastSquaresResidualThreshold=-1;
    auto place=[&](btRigidBody& x,const btVector3& u){
        x.setCenterOfMassTransform(start);x.setInterpolationWorldTransform(start);
        x.setFlags(0);x.setActivationState(DISABLE_DEACTIVATION);
        x.setLinearVelocity(u);world.addRigidBody(&x,1,0);
    };
    place(body,native?zero:velocity);
    place(spectator,velocity);
    if(native||kinematic)place(peer,native?velocity*btScalar(2):zero);
    OK(world.track(body,b));
    if(kinematic)OK(world.track(peer,p));
    D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
    auto attach=[&](unsigned policy,bool other,H& id){
        D6XJointV2 q{};
        q.version=D6X_ABI_V2;q.size=sizeof q;q.id=other?12:11;q.backend=D6X_PGS;
        q.frame_space[0]=kinematic?D6X_FRAME_COM:D6X_FRAME_WORLD;
        q.frame_space[1]=D6X_FRAME_COM;q.bodies[0]=p;q.bodies[1]=b;
        q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
        q.desc=input.desc;q.desc.preprocessing=D6_PRE_LEGACY;
        q.desc.axis[(axis+(other?2:1))%3].motion=D6_LOCKED;
        OK(rows.create(session,w,&q,sizeof q,0,policy,&id));
    };
    if(reverse)attach(peerPolicy,true,second);
    attach(D6J_HOST64,false,first);
    if(neighbour==External && !reverse)attach(peerPolicy,true,second);
    if(native)OK(d6::addBulletPGS(world,joint,true));
    const unsigned flags=unsigned(D6T_RESTART)|(native?unsigned(D6T_NATIVE):0u)|
                         (kinematic?unsigned(D6T_KINEMATIC):0u);
    D6TOptionsV2 o{D6T_ABI_V2,sizeof o,2,2,flags,0};
    D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,dt};
    if(native){
        CHECK(spatial.step(w,&o,sizeof o,&tick,sizeof tick,D6Z_GRID32)==D6_UNSUPPORTED);
        CHECK(body.getCenterOfMassPosition()==center && peer.getLinearVelocity()==velocity*btScalar(2));
    }
    double hostX=center[axis],x=hostX;
    for(unsigned step=1;step<=3;++step){
        hostX=double(btScalar(hostX)+velocity[axis]*btScalar(dt));
        if(kinematic)motion.m_graphicsWorldTrans.getOrigin()[axis]=btScalar(hostX);
        OK(spatial.step(w,&o,sizeof o,&tick,sizeof tick,mode));
        D6ZInfoV2 z{};OK(spatial.read(w,first,&z,sizeof z));
        CHECK(z.completed==step && z.mode==mode && z.position_bytes==(mode==D6Z_GRID32?4u:8u));
        D6VTraceV2 t{};
        OK(v.read(w,first,&t,sizeof t));
        CHECK(t.paired.policy==D6J_HOST64 && t.paired.phase.count==1);
        CHECK(t.paired.phase.completed==step && (t.paired.phase.integrated&2u));
        const auto& sample=t.body[1];
        CHECK(sample.valid && (sample.bytes==4 || sample.bytes==sizeof(btScalar)));
        CHECK(sample.bytes==8);
        const double before=x;
        const double dx=sign*speed*dt;
        x=mode==D6Z_GRID32?double(float(x)+float(dx)):x+dx;
        CHECK(sample.before[axis]==before && sample.after[axis]==x);
        for(int k=0;k<3;++k){
            CHECK(body.getCenterOfMassPosition()[k]==(k==axis?x:0));
            CHECK(body.getInterpolationWorldTransform().getOrigin()[k]==(k==axis?x:0));
            CHECK(body.getLinearVelocity()[k]==velocity[k]);
            CHECK(spectator.getCenterOfMassPosition()[k]==(k==axis?hostX:0));
            CHECK(spectator.getLinearVelocity()[k]==velocity[k]);
        }
        if(second){
            D6VTraceV2 other{};
            OK(v.read(w,second,&other,sizeof other));
            CHECK(other.paired.policy==peerPolicy && other.body[1].valid);
            CHECK(other.body[1].bytes==sample.bytes && other.body[1].after[axis]==x);
        }
        if(native){
            // Initial (0,2u) becomes (u,u) due solely to the Bullet joint.
            CHECK(peer.getLinearVelocity()[axis]==velocity[axis]);
            CHECK(peer.getCenterOfMassPosition()[axis]==hostX);
            ++natives;
        }
        if(kinematic){
            CHECK(peer.getCenterOfMassTransform()==motion.m_graphicsWorldTrans);
            CHECK(peer.getCenterOfMassPosition()[axis]==hostX);
            CHECK(!(t.paired.phase.integrated&1u));
            ++anchors;
        }
        std::fprintf(out,"%zu,%s,%d,%d,%u,%u,%u,%.17g,%.17g,%.17g,%.17g\n",
            sizeof(btScalar),name,axis,sign,step,peerPolicy,z.position_bytes,before,x,
            double(body.getCenterOfMassPosition()[axis]),double(spectator.getCenterOfMassPosition()[axis]));
        ++checks;
    }
    if(native)world.removeConstraint(&joint);
    if(second)OK(host.destroy(w,second));
    OK(host.destroy(w,first));
    if(p)OK(world.untrack(p));
    OK(world.untrack(b));
    if(native||kinematic)world.removeRigidBody(&peer);
    world.removeRigidBody(&spectator);world.removeRigidBody(&body);
    OK(world.unbind());++cases;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3 || argc==4);
    out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"host,case,axis,sign,step,peer_policy,bytes,before,expected,actual,spectator\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
    OK(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof v,&v));
    OK(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof spatial,&spatial));
    for(axis=0;axis<3;++axis)for(int s:{1,-1}){
        sign=s;
        mode=D6Z_RELATIVE64;
        run("relative",Solo);
        run("bullet_p2p",Point);
        run("kinematic",Kinematic);
        run("relative_mixed",External,D6J_MIXED64);
        run("relative_mixed_reverse",External,D6J_MIXED64,true);
        mode=D6Z_GRID32;
        run("grid",Solo);
        run("grid_mixed",External,D6J_MIXED64);
        run("grid_mixed_reverse",External,D6J_MIXED64,true);
    }
    CHECK(cases==48 && checks==3*cases && natives==18 && anchors==18);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("FP10 SHARED PASS host=%zu worlds=%u steps=%u p2p=%u kinematic=%u\n",sizeof(btScalar),cases,checks,natives,anchors);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"FP10 shared case=%s axis=%d sign=%d %s\n",label,axis,sign,e.what());
    return 1;
}
