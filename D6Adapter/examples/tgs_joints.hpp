#pragma once
#include <d6adapter/world.hpp>
#include <BulletDynamics/ConstraintSolver/btDistanceConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXSphericalConstraint.h>
#include <stdexcept>

namespace migrated {
enum Kind { Distance, Fixed, Revolute, Prismatic, Spherical, BuiltinD6 };
inline std::unique_ptr<btTypedConstraint> make(Kind kind,btRigidBody& driver,btRigidBody& follower) {
    const auto id=btTransform::getIdentity();
    std::unique_ptr<btTypedConstraint> result;
    switch (kind) {
        case Distance: {
            auto* d=new btDistanceConstraint(driver,follower,id.getOrigin(),id.getOrigin());
            result.reset(d);
            btDistanceConstraintParameters p;
            p.m_flags=BT_DISTANCE_MIN_ENABLED|BT_DISTANCE_MAX_ENABLED;
            p.m_minDistance=p.m_maxDistance=1;
            p.m_tolerance=0;
            if (!d->setParameters(p).isOk()) throw std::runtime_error("Distance settings");
            break;
        }
        case Fixed: result.reset(new btPhysXFixedConstraint(driver,follower,id,id)); break;
        case Revolute: result.reset(new btPhysXRevoluteConstraint(driver,follower,id,id)); break;
        case Prismatic: result.reset(new btPhysXPrismaticConstraint(driver,follower,id,id)); break;
        case Spherical: result.reset(new btPhysXSphericalConstraint(driver,follower,id,id)); break;
        case BuiltinD6: {
            auto* d=new btPhysXD6Constraint(driver,follower,id,id);
            result.reset(d);
            btPhysXD6Parameters p;
            for (int i=0;i<6;++i) p.m_motion[i]=i==1?BT_CONSTRAINT_LOCKED:BT_CONSTRAINT_FREE;
            if (!d->setParameters(p).isOk()) throw std::runtime_error("built-in D6 settings");
            break;
        }
    }
    if (!result) throw std::runtime_error("unknown migrated joint");
    return result;
}
}
