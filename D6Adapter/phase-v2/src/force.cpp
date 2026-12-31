#include "force.hpp"
#include "PhysXForceFeedback.h"
#include <limits>
namespace d6t {
static physx::PxVec3 pack(D6Vec3 v){return {v.x,v.y,v.z};}
bool evaluate(const D6BatchV1& plan,D6Vec3 offset,const float* total,float dt,float f,float t,
              D6Vec3& linear,D6Vec3& angular,bool& broken){
    physxbridge::D6DriveRows rows{};
    if(plan.count>physxbridge::D6DriveRows::Capacity)return false;
    rows.count=int(plan.count);
    for(int i=0;i<rows.count;++i){
        const auto& s=plan.rows[i];
        auto& r=rows.rows[i];
        r.linear0=pack(s.linear0);r.angular0=pack(s.angular0);
        r.flags=(s.flags&D6_OUTPUT_FORCE)?unsigned(physx::Px1DConstraintFlag::eOUTPUT_FORCE):0u;
    }
    physxbridge::D6ForceFeedback result;
    if(!physxbridge::computeD6ForceFeedback(rows,total,rows.count,pack(offset),dt,result))return false;
    const auto& p=result.linearImpulse;const auto& l=result.angularImpulse;
    linear={p.x,p.y,p.z};angular={l.x,l.y,l.z};
    const float disabled=std::numeric_limits<float>::max();
    broken=(f!=disabled || t!=disabled) && (p.magnitude()>f*dt || l.magnitude()>t*dt);
    return true;
}
}
