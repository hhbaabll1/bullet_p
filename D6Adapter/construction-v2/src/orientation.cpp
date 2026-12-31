#include "orientation.h"
#include <foundation/PxTransform.h>
#include <cmath>

namespace d6b {
using physx::PxQuat;
static PxQuat q(D6Quat x){return PxQuat(x.x,x.y,x.z,x.w);}
static D6Quat pack(const PxQuat& x){return {x.x,x.y,x.z,x.w};}
bool setter(D6DescV1& d) noexcept{
    const PxQuat a=q(d.frame[0].q),b=q(d.frame[1].q),t=q(d.angular_target);
    if (!a.isSane() || !b.isSane() || !t.isSane())return false;
    for(const auto& f:d.frame)if(!physx::PxVec3(f.p.x,f.p.y,f.p.z).isFinite())return false;
    d.frame[0].q=pack(a.getNormalized());
    d.frame[1].q=pack(b.getNormalized());
    d.angular_target=pack(t.getNormalized());
    return true;
}
bool body(D6Quat& raw,const D6Quat* previous) noexcept{
    PxQuat current=q(raw);
    if(!current.isUnit())return false;
    current=current.getNormalized();
    if(previous){
        const float dot=current.dot(q(*previous));
        if(std::fabs(dot)<=1e-6f)return false;
        if(dot<0)current=-current;
    }
    raw=pack(current);
    return true;
}
bool seed(D6Quat& candidate,D6Quat pose) noexcept{
    if(!q(candidate).isUnit() || !body(pose,nullptr))return false;
    const auto normalized=q(candidate).getNormalized();
    if(std::fabs(normalized.dot(q(pose)))<1-1e-6f)return false;
    candidate=pack(normalized);
    return true;
}
}
