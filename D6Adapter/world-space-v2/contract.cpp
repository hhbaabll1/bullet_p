#include <btBulletDynamicsCommon.h>
#include <d6space/origin.hpp>
#include <cstring>
#include <limits>
#include <iostream>
#define REQUIRE(x) do{if(!(x))throw std::runtime_error("line "+std::to_string(__LINE__)+" " #x);}while(0)
using namespace d6space;
template<class Fn> void reject(Fn f){
    try{f();}catch(const std::exception&){return;}
    throw std::runtime_error("expected rejection");
}
int main(){
    const Point shift{1048576,-524288,262144};
    const Origin a(shift);
    const Point x{shift.x+1./65536,shift.y-.25,shift.z+.375};
    const auto local=a.local(x);
    REQUIRE(local==btVector3(1./65536,-.25,.375));
    const auto y=a.absolute(local);
    REQUIRE(y.x==x.x && y.y==x.y && y.z==x.z);
    btSphereShape shape(.25);
    btRigidBody b(1,nullptr,&shape,btVector3(1,1,1)),fixed(0,nullptr,&shape);
    auto t=btTransform::getIdentity();
    t.setRotation(btQuaternion(btVector3(0,1,0),btScalar(.4)));
    t.setOrigin(btVector3(1048576.25,-524288.5,262145));
    b.setCenterOfMassTransform(t);
    auto prev=t;prev.getOrigin()[0]-=1;
    b.setInterpolationWorldTransform(prev);
    b.setLinearVelocity(btVector3(-1,2,3));
    b.setAngularVelocity(btVector3(1,-2,4));
    b.applyCentralForce(btVector3(2,3,4));
    a.importBody(b);
    REQUIRE(a.worldTransform(b.getCenterOfMassTransform())==t);
    REQUIRE(a.worldTransform(b.getInterpolationWorldTransform())==prev);
    REQUIRE(b.getLinearVelocity()==btVector3(-1,2,3) && b.getAngularVelocity()==btVector3(1,-2,4));
    REQUIRE(b.getTotalForce()==btVector3(2,3,4));
    a.place(fixed,x);
    REQUIRE(fixed.getCenterOfMassPosition()==local && fixed.getInterpolationWorldTransform().getOrigin()==local);
    const auto snapshot=fixed.getWorldTransform();
    reject([&]{a.place(fixed,{x.x,x.y,NAN});});
    REQUIRE(fixed.getWorldTransform()==snapshot);
    reject([&]{Origin bad({NAN,0,0});});
    const auto max=std::numeric_limits<double>::max();
    reject([&]{Origin({max,0,0}).local({-max,0,0});});
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher disp(&cfg);
    btDbvtBroadphase bp;
    btSequentialImpulseConstraintSolver si;
    btDiscreteDynamicsWorld world(&disp,&bp,&si,&cfg);
    world.addRigidBody(&fixed);
    reject([&]{a.importBody(fixed);});
    reject([&]{a.place(fixed,x);});
    world.removeRigidBody(&fixed);
    btDefaultMotionState motion;
    btRigidBody controlled(0,&motion,&shape);
    reject([&]{a.importBody(controlled);});
    for(unsigned k=0;k<2;++k)for(auto tag:{D6X_FRAME_ACTOR,D6X_FRAME_COM}){
        D6XJointV2 d{};
        d.frame_space[k]=D6X_FRAME_WORLD;d.frame_space[1-k]=tag;
        d.bodies[1-k]=77;
        d.desc.frame[k].p.x=float(x.x);
        d.desc.frame[k].p.y=float(x.y);
        d.desc.frame[k].p.z=float(x.z);
        d.desc.frame[k].q.w=1;
        d.desc.frame[1-k].p.z=.75f;d.actor_in_com[1-k].p.z=.25f;
        const auto raw=d;
        Anchors p{};
        p[k]=x;
        auto result=a.joint(d,p);
        REQUIRE(a.worldAnchor(result,k).x==x.x && a.worldAnchor(result,k).y==x.y && a.worldAnchor(result,k).z==x.z);
        REQUIRE(a.worldAnchor(a.joint(d),k).x!=x.x);
        REQUIRE(!std::memcmp(&d,&raw,sizeof d));
        result.desc.frame[k].p=d.desc.frame[k].p;
        REQUIRE(!std::memcmp(&result,&d,sizeof d));
        reject([&]{a.worldAnchor(d,1-k);});
        reject([&]{a.worldAnchor(d,2);});
        p[1-k]=x;reject([&]{a.joint(d,p);});p[1-k].reset();
        p[k]=Point{max,0,0};reject([&]{a.joint(d,p);});
        p[k]=x;
        d.frame_space[k]=D6X_FRAME_ACTOR;
        REQUIRE(a.worldAnchor(a.joint(d,p),k).x==x.x);
        d.bodies[k]=21;
        d.frame_space[k]=D6X_FRAME_WORLD;
        REQUIRE(a.worldAnchor(a.joint(d,p),k).x==x.x);
        d.frame_space[k]=127;reject([&]{a.joint(d);});
    }
    std::cout<<"CONTRACT PASS scalar="<<sizeof(btScalar)<<"\n";
}
