#pragma once
#include <d6adapter/world.hpp>
#include "wire.hpp"
#include <BulletCollision/BroadphaseCollision/btBroadphaseProxy.h>
#include <BulletCollision/CollisionShapes/btCollisionShape.h>
#include <BulletDynamics/Dynamics/btPhysXTgsBody.h>
#include <array>

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
namespace detail {

struct ActorState {
    bool motionDriven=false;
    uint64_t id=0;

private:
    // The application supplies the actor and its shape. Compare their physical
    // properties in local space, independently of the current world pose.
    struct Properties {
        std::array<uint32_t,7> flags={};
        std::array<btScalar,15> values={};
        btVector3 inertia{0,0,0},gravity{0,0,0},anisotropy{0,0,0};
        btVector3 scale{0,0,0},low{0,0,0},high{0,0,0};

        void read(const btRigidBody& b) {
            const auto& shape=*b.getCollisionShape();
            const auto& proxy=*b.getBroadphaseHandle();
            flags={{uint32_t(b.getCollisionFlags()),uint32_t(b.getFlags()),
                    uint32_t(proxy.m_collisionFilterGroup),uint32_t(proxy.m_collisionFilterMask),
                    uint32_t(shape.getShapeType()),uint32_t(b.hasAnisotropicFriction()),
                    uint32_t(b.hasAnisotropicFriction(btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION))}};
            values={{b.getInvMass(),b.getLinearDamping(),b.getAngularDamping(),
                     b.getLinearSleepingThreshold(),b.getAngularSleepingThreshold(),
                     b.getFriction(),b.getRollingFriction(),b.getSpinningFriction(),b.getRestitution(),
                     b.getContactProcessingThreshold(),b.getContactStiffness(),b.getContactDamping(),
                     b.getCcdMotionThreshold(),b.getCcdSweptSphereRadius(),shape.getMargin()}};
            inertia=b.getInvInertiaDiagLocal();
            gravity=b.getGravity();
            anisotropy=b.getAnisotropicFriction();
            scale=shape.getLocalScaling();
            shape.getAabb(btTransform::getIdentity(),low,high);
        }
        void io(Wire& w) {
            for (auto& v:flags) w.io(v);
            for (auto& v:values) w.io(v);
            w.io(inertia); w.io(gravity); w.io(anisotropy);
            w.io(scale); w.io(low); w.io(high);
        }
        bool same(const Properties& p) const {
            return flags==p.flags && values==p.values && equal(inertia,p.inertia) &&
                equal(gravity,p.gravity) && equal(anisotropy,p.anisotropy) &&
                equal(scale,p.scale) && equal(low,p.low) && equal(high,p.high);
        }
    } properties;
    bool runtime=false;
    btPhysXRigidRuntimeSnapshot state;
    btQuaternion rotation=btQuaternion::getIdentity();
    uint32_t activation=0;
    btScalar deactivation=0,hitFraction=1;
    btTransform interpolation=btTransform::getIdentity();
    btVector3 interpLinear{0,0,0},interpAngular{0,0,0},push{0,0,0},turn{0,0,0};

    static bool equal(const btVector3& a,const btVector3& b) {
        return a.x()==b.x() && a.y()==b.y() && a.z()==b.z();
    }
    template<class W> bool supported(W& world,btRigidBody& b) const {
        if(b.isKinematicObject()){
            btTransform pending;
            if(!motionDriven || !b.getMotionState() || b.getPhysXKinematicTarget(pending) ||
               b.getPhysXRuntime().enabled() || b.getInvMass()!=0)return false;
        }
        const auto& lifecycle=world.getConstraintLifecycle();
        const int i=b.getWorldArrayIndex();
        // Kinematic target/settling phases and suspension have private state
        // which the public rigid runtime snapshot cannot reconstruct.
        if (lifecycle.busy() || i<0 || i>=world.getNumCollisionObjects() ||
            world.getCollisionObjectArray()[i]!=&b || !b.getCollisionShape() ||
            !b.getBroadphaseHandle() || b.isPhysXSimulationDisabled() ||
            b.getActivationState()==DISABLE_SIMULATION) return false;
        if (b.isStaticOrKinematicObject()) return !b.getPhysXRuntime().enabled();
        if (b.getPhysXRuntime().enabled()) return true;
        // The ordinary path cannot clear the PhysX acceleration-dirty bit.
        // Check both source and destination before committing any changes.
        const auto* loads=lifecycle.getForceState(b);
        return loads && !loads->loaded() && !loads->m_retain && !loads->m_accelerationDirty;
    }
    static void transform(Wire& w,btTransform& t) {
        w.io(t.getOrigin());
        for (int i=0;i<3;++i) w.io(t.getBasis()[i]);
    }
    void runtimeIO(Wire& w) {
        auto& r=state.m_runtime;
        auto& s=r.m_settings;
        w.io(s.m_sleepThreshold); w.io(s.m_stabilizationThreshold);
        w.io(s.m_wakeCounterReset); w.io(s.m_enableStabilization);
        // A rigid runtime has precisely one motion record and sleep filter.
        r.m_motion.resize(1);
        r.m_filters.resize(1);
        auto& m=r.m_motion[0];
        w.io(m.m_linearDamping); w.io(m.m_angularDamping);
        w.io(m.m_maxLinearVelocity); w.io(m.m_maxAngularVelocity); w.io(m.m_disableGravity);
        auto& f=r.m_filters[0];
        w.io(f.m_wakeCounter); w.io(f.m_linear); w.io(f.m_angular);
        w.io(r.m_wakeCounter); w.io(r.m_freezeTime); w.io(r.m_accelerationScale);
        w.io(r.m_sleeping); w.io(r.m_frozen); w.io(r.m_readyForSleep);
        // m_sleepTransitions belongs to the destination scene's notification queue.
        auto& a=state.m_forces;
        w.io(a.m_linear); w.io(a.m_angular); w.io(a.m_linearStep); w.io(a.m_angularStep);
        w.io(a.m_retain); w.io(a.m_accelerationDirty);
    }
    bool valid() const {
        const auto& s=state;
        if (!id || activation>DISABLE_DEACTIVATION || !(deactivation>=0) ||
            !(hitFraction>=0 && hitFraction<=1) || !s.m_tgs.valid() ||
            !btConstraintTransformValid(s.m_pose) || !btConstraintTransformValid(interpolation) ||
            !(btFabs(rotation.length2()-1)<=btScalar(1e-4)) ||
            !btConstraintVectorFinite(s.m_linearVelocity) || !btConstraintVectorFinite(s.m_angularVelocity) ||
            !btConstraintVectorFinite(s.m_force) || !btConstraintVectorFinite(s.m_torque) ||
            !btConstraintVectorFinite(interpLinear) || !btConstraintVectorFinite(interpAngular) ||
            !btConstraintVectorFinite(push) || !btConstraintVectorFinite(turn)) return false;
        // Preserve either an explicitly authored signed quaternion or an
        // unmodified solver matrix. A matrix round trip can change its last bits.
        if (!(btMatrix3x3(rotation)==s.m_pose.getBasis()) && !(s.m_pose.getRotation()==rotation))
            return false;
        if (!runtime) return true;
        return s.m_runtime.valid(1) && s.m_forces.valid() &&
            btPhysXTgsIsAxisMask(s.m_linearFactor) && btPhysXTgsIsAxisMask(s.m_angularFactor) &&
            (!s.m_runtime.m_sleeping || (!s.m_forces.loaded() && s.m_linearVelocity.isZero() &&
              s.m_angularVelocity.isZero() && s.m_force.isZero() && s.m_torque.isZero()));
    }

public:
    template<class W> bool capture(W& world,btRigidBody& body) {
        if (!id || !supported(world,body)) return false;
        properties.read(body);
        runtime=body.getPhysXRuntime().enabled();
        if (runtime) {
            if (!body.capturePhysXRuntime(state)) return false;
        } else {
            state.m_pose=body.getCenterOfMassTransform();
            state.m_linearVelocity=body.getLinearVelocity();
            state.m_angularVelocity=body.getAngularVelocity();
            state.m_force=body.getTotalForce();
            state.m_torque=body.getTotalTorque();
            state.m_tgs=body.getPhysXTgsRigidBodySettings();
            state.m_linearFactor=body.getLinearFactor();
            state.m_angularFactor=body.getAngularFactor();
        }
        rotation=body.getCenterOfMassRotation();
        activation=uint32_t(body.getActivationState());
        deactivation=body.getDeactivationTime();
        hitFraction=body.getHitFraction();
        interpolation=body.getInterpolationWorldTransform();
        interpLinear=body.getInterpolationLinearVelocity();
        interpAngular=body.getInterpolationAngularVelocity();
        push=body.getPushVelocity();
        turn=body.getTurnVelocity();
        return valid();
    }
    void io(Wire& w) {
        w.io(id); properties.io(w); w.io(runtime);
        transform(w,state.m_pose); w.io(rotation);
        w.io(state.m_linearVelocity); w.io(state.m_angularVelocity);
        w.io(state.m_force); w.io(state.m_torque);
        w.io(state.m_linearFactor); w.io(state.m_angularFactor);
        auto& t=state.m_tgs;
        w.io(t.m_maxLinearVelocity); w.io(t.m_maxAngularVelocity);
        uint32_t p=uint32_t(t.m_positionIterations),v=uint32_t(t.m_velocityIterations);
        w.io(p); w.io(v);
        if (!w.good() || p>255 || v>255) return w.fail();
        t.m_positionIterations=int(p); t.m_velocityIterations=int(v);
        w.io(activation); w.io(deactivation); w.io(hitFraction);
        transform(w,interpolation); w.io(interpLinear); w.io(interpAngular);
        w.io(push); w.io(turn);
        if (w.good() && runtime) runtimeIO(w);
        if (w.good() && !valid()) w.fail();
    }
    template<class W> bool matches(W& world,btRigidBody& body) const {
        if (!valid() || !supported(world,body) || runtime!=body.getPhysXRuntime().enabled() ||
            !equal(state.m_linearFactor,body.getLinearFactor()) ||
            !equal(state.m_angularFactor,body.getAngularFactor())) return false;
        Properties target;
        target.read(body);
        return properties.same(target);
    }
    template<class W> bool apply(W& world,btRigidBody& body) const {
        if (!matches(world,body)) return false;
        if (runtime) {
            if (!body.restorePhysXRuntime(state)) return false;
        } else {
            if (!body.setPhysXTgsRigidBodySettings(state.m_tgs)) return false;
            body.setLinearVelocity(state.m_linearVelocity);
            body.setAngularVelocity(state.m_angularVelocity);
            // Bullet's accumulators already contain the per-axis factors.
            // Temporarily bypass them to avoid scaling twice or dividing by zero.
            body.clearForces();
            body.setLinearFactor(btVector3(1,1,1));
            body.setAngularFactor(btVector3(1,1,1));
            body.applyCentralForce(state.m_force);
            body.applyTorque(state.m_torque);
            body.setLinearFactor(state.m_linearFactor);
            body.setAngularFactor(state.m_angularFactor);
        }
        if (btMatrix3x3(rotation)==state.m_pose.getBasis())
            body.setCenterOfMassPose(state.m_pose.getOrigin(),rotation);
        else body.setCenterOfMassTransform(state.m_pose);
        body.setInterpolationWorldTransform(interpolation);
        body.setInterpolationLinearVelocity(interpLinear);
        body.setInterpolationAngularVelocity(interpAngular);
        body.setPushVelocity(push); body.setTurnVelocity(turn);
        body.setHitFraction(hitFraction);
        body.setDeactivationTime(deactivation);
        body.forceActivationState(int(activation));
        world.updateSingleAabb(&body);
        return body.getActivationState()==int(activation) && body.getCenterOfMassRotation()==rotation;
    }
};

} // namespace detail
}
} // namespace d6
