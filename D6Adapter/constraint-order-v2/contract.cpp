#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <d6order/scope.hpp>
#include <iostream>
#include <array>
#include <cmath>
#define MUST(x) do { if(!(x))throw std::runtime_error("line "+std::to_string(__LINE__)+" " #x); } while(0)
using d6order::Key;
using d6order::Scope;
using Order = std::array<int,3>;
template<typename F>void invalid(F f){
    try{f();}catch(const std::invalid_argument&){return;}
    throw std::runtime_error("invalid order accepted");
}
using Output=std::vector<btScalar>;
Output trial(int backend,Order sequence,bool native,bool enabled,bool edge=false){
    const auto eye=btTransform::getIdentity();
    const btVector3 unit(1,1,1),zero(0,0,0);
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broad;
    btPhysXTgsDynamicsWorld world(&dispatcher,&broad,&config);
    world.setGravity(zero);world.setTgsIterations(4,2);world.setTgsNativeFloatArithmetic(native);
    auto& si=world.getSolverInfo();si.m_numIterations=6;si.m_solverMode=0;
    si.m_splitImpulse=false;si.m_leastSquaresResidualThreshold=-1;
    btSphereShape shape(.1);
    btRigidBody a(1,nullptr,&shape,unit),b(2,nullptr,&shape,unit),c(3,nullptr,&shape,unit),d(4,nullptr,&shape,unit);
    for(auto* body:{&a,&b,&c,&d}){
        body->setCenterOfMassTransform(eye);body->setInterpolationWorldTransform(eye);
        body->setActivationState(DISABLE_DEACTIVATION);body->setFlags(0);
        world.addRigidBody(body,1,0);
    }
    btPoint2PointConstraint p0(a,b,zero,zero),p1(a,c,zero,zero),p2(a,d,zero,zero),foreign(a,d,zero,zero);
    btPhysXFixedConstraint f0(a,b,eye,eye),f1(a,c,eye,eye),f2(a,d,eye,eye);
    btTypedConstraint* points[]={&p0,&p1,&p2};
    btTypedConstraint* fixed[]={&f0,&f1,&f2};
    btTypedConstraint* owners[3];
    bool tgs[3];
    for(int k:sequence){
        tgs[k]=backend==1 || (backend==2 && k==2) || (backend==3 && k!=2);
        owners[k]=tgs[k]?fixed[k]:points[k];
        world.addConstraint(owners[k],true);
        MUST(world.setConstraintBackend(owners[k],tgs[k]?BT_CONSTRAINT_BACKEND_PHYSX_TGS:BT_CONSTRAINT_BACKEND_BULLET).isOk());
    }
    std::vector<Key> keys;
    for(int k:sequence)keys.push_back({owners[k],std::uint64_t(41+k)});
    if(edge){
        invalid([&]{Scope bad(world,{});});
        auto input=keys;
        input[1].id=0;invalid([&]{Scope bad(world,input);});
        input=keys;input[2].id=keys[0].id;invalid([&]{Scope bad(world,input);});
        input=keys;input[2].constraint=keys[1].constraint;invalid([&]{Scope bad(world,input);});
        input=keys;input[1].constraint=nullptr;invalid([&]{Scope bad(world,input);});
        input=keys;input[0].constraint=&foreign;invalid([&]{Scope bad(world,input);});
        Scope stale(world,keys);
        world.removeConstraint(owners[sequence[0]]);
        world.addConstraint(owners[sequence[0]],true);
        MUST(world.setConstraintBackend(owners[sequence[0]],BT_CONSTRAINT_BACKEND_BULLET).isOk());
        MUST(world.stepSimulation(1./128,1,1./128)==1 && stale.counts.stale>0);
    }
    Output out;
    for(int frame=0;frame<8;++frame){
        a.applyCentralForce(btVector3(3,-1,1));b.applyCentralForce(btVector3(-4,7,2));
        c.applyCentralForce(btVector3(2,1,-3));d.applyCentralForce(btVector3(5,-2,4));
        auto step=[&]{MUST(world.stepSimulation(1./128,1,1./128)==1 && world.getTgsStatus().isOk());};
        if(enabled){
            Scope order(world,keys);
            if(!frame){ Scope nested(world,keys); MUST(!nested.counts.stale); }
            step();
            MUST(order.counts.stale==0);
            MUST(backend==0 ? order.counts.discrete==1 : order.counts.mixed==1);
        }else step();
        if(!edge)for(int i=0;i<3;++i)MUST(world.getConstraint(i)==owners[sequence[i]]);
        for(auto* body:{&a,&b,&c,&d})for(int j=0;j<3;++j){
            const auto v=body->getLinearVelocity()[j];MUST(std::isfinite(v));out.push_back(v);
            out.push_back(body->getCenterOfMassPosition()[j]);
        }
    }
    MUST(b.getLinearVelocity().length2()>0 && c.getLinearVelocity().length2()>0 && d.getLinearVelocity().length2()>0);
    for(auto* joint:owners)world.removeConstraint(joint);
    for(auto* body:{&a,&b,&c,&d})world.removeRigidBody(body);
    return out;
}
int main(){
    int count=0,diverged=0;
    for(int mode=0;mode<4;++mode)for(int native=0;native<=(mode!=0);++native){
        Order seq={0,1,2};
        const auto ref=trial(mode,seq,native,false);
        do {
            if(trial(mode,seq,native,false)!=ref)++diverged;
            MUST(trial(mode,seq,native,true)==ref);
            ++count;
        }while(std::next_permutation(seq.begin(),seq.end()));
    }
    trial(0,{0,1,2},false,true,true);
    MUST(diverged>0 && count==42);
    std::cout<<"CONTRACT PASS scalar="<<sizeof(btScalar)<<" permutations="<<count<<" divergent_off="<<diverged<<"\n";
}
