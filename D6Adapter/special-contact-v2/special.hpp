#pragma once
#include <d6s/host.h>
#include <BulletDynamics/Dynamics/btRigidBody.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooksInternal.h>
#include <BulletCollision/CollisionDispatch/btManifoldResult.h>
#include <cmath>
#include <unordered_map>
#include <vector>
namespace d6s {
using Object=btCollisionObject;
struct Torque {
    int normal;
    btVector3 j[2];
    btScalar inverse,target,mu,lambda;
    bool spin;
};
struct Pair {
    const Object* body[2];
    bool slide,anis;
    btScalar roll,spin;
    std::vector<Torque> rows;
    void transform(btVector3& v,int mode)const {
        for(auto* o:body) if(o->hasAnisotropicFriction(mode)){
            const auto& R=o->getWorldTransform().getBasis();
            v=R*((v*R)*o->getAnisotropicFriction());
        }
    }
    void tangents(btVector3 (&axes)[2],const btVector3& normal)const;
};
struct Call {
    D6SReportV2 info{};
    std::unordered_map<const void*,Pair> blocks;
    const void* world=nullptr;
    btScalar gyroCap=0;
    Pair* find(const void* key){
        auto it=blocks.find(key);
        return it==blocks.end()?nullptr:&it->second;
    }
    void bind(const void*,const Object&,const Object&,bool,bool);
    btVector3 gyro(btRigidBody&,btScalar,btScalar);
};
extern thread_local Call* active;
[[noreturn]] inline void reject(unsigned reason){
    active->info.reason=reason;
    btHook::fail("D6S special contact rejected");
}
inline bool enabled(unsigned bit){return active && (active->info.flags&bit);}
inline bool valid(const btVector3& v){
    return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}
}
