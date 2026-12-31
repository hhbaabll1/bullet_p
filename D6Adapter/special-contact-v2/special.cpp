#include "special.hpp"
#include <algorithm>
namespace d6s {
thread_local Call* active=nullptr;
void Call::bind(const void* key,const Object& a,const Object& b,bool patch,bool moving){
    blocks.erase(key);
    Pair pair{};
    pair.body[0]=&a;pair.body[1]=&b;
    bool torque=false;
    for(auto* o:pair.body){
        const bool slide=o->hasAnisotropicFriction(Object::CF_ANISOTROPIC_FRICTION);
        const bool roll=o->hasAnisotropicFriction(Object::CF_ANISOTROPIC_ROLLING_FRICTION);
        pair.slide|=slide;pair.anis|=roll;
        torque|=o->getRollingFriction()!=0 || o->getSpinningFriction()!=0;
        if(slide || roll){
            const auto& k=o->getAnisotropicFriction();
            for(int i=0;i<3;++i)
                if(!std::isfinite(k[i]) || k[i]<0 || (slide && k[i]==0))reject(D6S_MATERIAL);
        }
    }
    if(patch){
        ++info.patch_pairs;
        if(enabled(D6S_COLD))++info.cold_pairs;
    }
    if(!torque && !pair.slide && !pair.anis)return;
    if(!patch)reject(D6S_ROUTE);
    if((pair.slide&&!enabled(D6S_SLIDE)) || (torque&&!enabled(D6S_TORSION)) ||
       (pair.anis&&!enabled(D6S_ROLLING)))reject(D6S_PERMISSION);
    if((pair.slide||pair.anis) && moving)reject(D6S_CONVEYOR);
    if(torque){
        for(auto* o:pair.body)
            for(auto x:{o->getRollingFriction(),o->getSpinningFriction(),o->getFriction()})
                if(!std::isfinite(x)||x<0)reject(D6S_MATERIAL);
        pair.roll=btManifoldResult::calculateCombinedRollingFriction(&a,&b);
        pair.spin=btManifoldResult::calculateCombinedSpinningFriction(&a,&b);
        if(!std::isfinite(pair.roll)||!std::isfinite(pair.spin))reject(D6S_MATERIAL);
    }
    if(pair.anis)++info.rolling_pairs;
    blocks.emplace(key,std::move(pair));
}
void Pair::tangents(btVector3 (&axes)[2],const btVector3& n)const {
    for(auto& t:axes){
        transform(t,Object::CF_ANISOTROPIC_FRICTION);
        if(!valid(t)||!std::isfinite(t.length2())||!(t.length2()>0))reject(D6S_MATERIAL);
        if(btFabs(t.dot(n))>btScalar(.001)*t.length()*n.length())reject(D6S_TANGENCY);
    }
    const auto c=axes[0].normalized().dot(axes[1].normalized());
    if(!(btScalar(1)-c*c>=btScalar(.001)))reject(D6S_GRAM);
    ++active->info.slide_patches;
}
btVector3 Call::gyro(btRigidBody& b,btScalar dt,btScalar cap){
    const int f=b.getFlags();
    btVector3 dv(0,0,0);
    if(!(f&(BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT|BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD|
            BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY)))return dv;
    if(f&BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT){
        if(!std::isfinite(cap)||cap<0)reject(D6S_MATERIAL);
        dv-=b.computeGyroscopicForceExplicit(cap)*b.getInvInertiaTensorWorld()*dt;
    }
    if(f&BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD)dv+=b.computeGyroscopicImpulseImplicit_World(dt);
    if(f&BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY)dv+=b.computeGyroscopicImpulseImplicit_Body(dt);
    if(!valid(dv)||!std::isfinite(dv.length2()))reject(D6S_OVERFLOW);
    ++info.gyro_bodies;
    info.peak_gyro=std::max(info.peak_gyro,double(dv.length()));
    return dv;
}
}
extern "C" D6Status d6s_step(const D6XHostV2* host,D6XHandle world,const D6XStepV2* s,
                               uint32_t bytes,uint32_t flags,D6SReportV2* out,uint32_t capacity){
    if(!host||!s||!out)return D6_INVALID;
    if(capacity<sizeof(*out))return D6_BUFFER_SIZE;
    if(host->version!=D6X_ABI_V2 || host->size<sizeof(*host) ||
       host->scalar_bytes!=sizeof(btScalar) || !host->step)return D6_ABI_MISMATCH;
    if(d6s::active)return D6_BUSY;
    d6s::Call call;
    auto& r=call.info;
    r.version=D6S_ABI_V2;r.size=sizeof r;r.flags=flags;
    if((flags&~D6S_ALL)||((flags&D6S_ROLLING)&&!(flags&D6S_TORSION))){
        r.reason=D6S_OPTIONS;*out=r;return D6_INVALID;
    }
    struct Scope {~Scope(){d6s::active=nullptr;}} guard;
    if(flags)d6s::active=&call;
    D6Status rc=D6_INTERNAL;
    try {rc=host->step(world,s,bytes);}catch(...){rc=D6_INTERNAL;}
    if(r.reason)rc=D6_UNSUPPORTED;
    *out=r;
    return rc;
}
