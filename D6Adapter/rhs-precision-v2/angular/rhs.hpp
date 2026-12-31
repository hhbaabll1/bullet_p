#pragma once
#include <d6z/host.h>
#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>
#include <unordered_map>
#include <cmath>
#include <stdexcept>

// Private to the two adapter objects. The Bullet session is the base subobject,
// never extended by an out-of-tree ABI change. Only runPhases owns mode 3.
namespace d6rhs {
struct Axes {
    unsigned linear=0,angular=0;
    bool rotated=false;
    void addSpin(const btVector3& j) {
        unsigned mask=0;
        for(int k=0;k<3;++k)if(j[k]!=0)mask|=1u<<k;
        if(mask && !(mask&(mask-1)))angular|=mask;
    }
    bool axial(const btVector3& omega) const {
        unsigned spin=0;
        for(int k=0;k<3;++k)if(omega[k]!=0)spin|=1u<<k;
        return !shared && spin && !(spin&(spin-1)) && (spin&angular);
    }
    bool shared=false;
    void add(const btVector3& j) {
        unsigned mask=0;
        for (int k=0;k<3;++k) if (j[k]!=0) mask|=1u<<k;
        // An oblique linear constraint does not justify reducing the precision
        // of every world component on which the direction has a projection.
        if (mask && !(mask&(mask-1))) linear|=mask;
    }
    unsigned selected() const { return shared?0u:linear; }
};
struct Plan : btTwo::Session {
    std::unordered_map<const btRigidBody*,Axes> axes;
    unsigned mask(const btRigidBody* b) const {
        auto it=axes.find(b);
        return it==axes.end()?0u:it->second.selected();
    }
    void exclude(const btRigidBody* b) {
        auto it=axes.find(b);
        if(it!=axes.end())it->second.shared=true;
    }
};
inline Plan& plan(btTwo::Session& p){return static_cast<Plan&>(p);}
inline btScalar predict(btScalar x, btScalar velocity, btScalar dt) {
    // The original predictor rounds the multiply before adding the origin.
    // Cast explicitly, even if the consumer compiles with contraction enabled.
    volatile float dx=float(velocity)*float(dt);
    const float result=float(x)+dx;
    if(!std::isfinite(result))throw std::domain_error("invalid constraint-axis prediction");
    return btScalar(result);
}
}
