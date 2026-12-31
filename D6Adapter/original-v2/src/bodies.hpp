#pragma once
#include <d6x/original.h>
#include <btBulletDynamicsCommon.h>
#include <BulletCollision/CollisionShapes/btStaticPlaneShape.h>
#include <cmath>
#include <memory>
#include <stdexcept>

// Only worker-owned objects ever enter the original Bullet world. No motion
// state on ordinary bodies: the original rollback transaction requires this.
class Body {
    struct Target final : btMotionState {
        btTransform next;
        explicit Target(const btTransform& t): next(t) {}
        void getWorldTransform(btTransform& t) const override { t=next; }
        void setWorldTransform(const btTransform&) override {}
    };
    std::unique_ptr<btCollisionShape> shape_;
    std::unique_ptr<Target> target_;
    std::unique_ptr<btRigidBody> body_;

    static void require(bool condition,const char* error) {
        if(!condition) throw std::invalid_argument(error);
    }
    static bool nonnegative(float x) { return std::isfinite(x) && x>=0; }
    static bool response(float x) { return nonnegative(x) && (!x || std::isfinite(1.f/x)); }
    static bool finite3(const btVector3& v) {
        return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
    }
    static btVector3 vectorOf(D6Vec3 v) {
        btVector3 b(v.x,v.y,v.z);
        require(finite3(b),"Body: nonfinite vector");
        return b;
    }
    static btVector3 inertiaOf(float m,D6Vec3 v) {
        require(response(m),"Body: invalid mass");
        if(!m) return btVector3(0,0,0);
        require(response(v.x)&&response(v.y)&&response(v.z),"Body: invalid principal inertia");
        return vectorOf(v);
    }
    static btTransform transformOf(const D6Pose& p) {
        const btQuaternion q(p.q.x,p.q.y,p.q.z,p.q.w);
        require(std::abs(q.length2()-1.f)<.01f,"Body: invalid COM orientation");
        return btTransform(q,vectorOf(p.p));
    }
    static D6Vec3 value(const btVector3& v) { return {v.x(),v.y(),v.z()}; }
    static D6Pose value(const btTransform& t) {
        const btQuaternion q=t.getRotation();
        return {value(t.getOrigin()),{q.x(),q.y(),q.z(),q.w()}};
    }
    void wake() {
        if(config.flags&(D6O_NEVER_SLEEP|D6O_KINEMATIC))
            body_->forceActivationState(DISABLE_DEACTIVATION);
        body_->activate(true);
    }
public:
    D6OBody config;
    explicit Body(const D6OBody& d): config(d) {
        static_assert(sizeof(btScalar)==4,"Original bodies require FP32 Bullet");
        require(d.id && !(d.flags&~uint32_t(D6O_KINEMATIC|D6O_NEVER_SLEEP|D6O_SLIDING_ANISO|D6O_ROLLING_ANISO)),
                "Body: invalid id or flags");
        const bool kinematic=(d.flags&D6O_KINEMATIC)!=0;
        require(!kinematic || d.mass==0,"Body: kinematic mass must be zero");
        const btVector3 inertia=inertiaOf(d.mass,d.inertia);
        config.inertia=value(inertia);
        const btTransform start=transformOf(d.pose);
        const btVector3 linear=vectorOf(d.linear),angular=vectorOf(d.angular);
        const btVector3 dim=vectorOf(d.dimensions);
        switch(d.shape) {
            case D6O_SPHERE:
                require(dim.x()>0,"Body: invalid radius");
                shape_.reset(new btSphereShape(dim.x()));
                break;
            case D6O_BOX:
                require(dim.x()>0 && dim.y()>0 && dim.z()>0,"Body: invalid half extents");
                shape_.reset(new btBoxShape(dim));
                break;
            case D6O_PLANE:
                require(!d.mass && std::isnormal(dim.length2()) && std::isfinite(d.plane_constant),
                        "Body: invalid plane or dynamic plane");
                shape_.reset(new btStaticPlaneShape(dim,d.plane_constant));
                break;
            default: throw std::invalid_argument("Body: unknown shape");
        }
        require(!(d.gyro&~(BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT|BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD|
                          BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY)),"Body: unknown gyro flags");
        require(nonnegative(d.linear_damping)&&d.linear_damping<=1 &&
                nonnegative(d.angular_damping)&&d.angular_damping<=1,"Body: invalid damping");
        require(nonnegative(d.friction)&&nonnegative(d.rolling)&&nonnegative(d.spinning)&&
                nonnegative(d.restitution),"Body: invalid material");
        require(nonnegative(d.ccd_threshold)&&std::isfinite(d.ccd_threshold*d.ccd_threshold)&&
                nonnegative(d.ccd_radius),"Body: invalid CCD parameters");
        const bool sliding=(d.flags&D6O_SLIDING_ANISO)!=0,rolling=(d.flags&D6O_ROLLING_ANISO)!=0;
        const btVector3 anisotropy=vectorOf(d.anisotropy);
        if(sliding||rolling)
            for(int i=0;i<3;++i)
                require(sliding ? anisotropy[i]>0 : anisotropy[i]>=0,"Body: invalid anisotropy");

        if(kinematic) target_.reset(new Target(start));
        body_.reset(new btRigidBody(d.mass,target_.get(),shape_.get(),inertia));
        auto& b=*body_;
        if(kinematic)
            b.setCollisionFlags((b.getCollisionFlags()&~btCollisionObject::CF_STATIC_OBJECT)|
                                btCollisionObject::CF_KINEMATIC_OBJECT);
        if(kinematic || (d.flags&D6O_NEVER_SLEEP)) b.setActivationState(DISABLE_DEACTIVATION);
        b.setFlags(d.gyro);
        b.setCenterOfMassTransform(start);
        b.setInterpolationWorldTransform(start);
        b.setLinearVelocity(linear);
        b.setAngularVelocity(angular);
        b.setDamping(d.linear_damping,d.angular_damping);
        b.setFriction(d.friction);
        b.setRollingFriction(d.rolling);
        b.setSpinningFriction(d.spinning);
        b.setRestitution(d.restitution);
        b.setCcdMotionThreshold(d.ccd_threshold);
        b.setCcdSweptSphereRadius(d.ccd_radius);
        if(sliding||rolling)
            b.setAnisotropicFriction(anisotropy,(sliding?int(btCollisionObject::CF_ANISOTROPIC_FRICTION):0)|
                                               (rolling?int(btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION):0));
    }
    btRigidBody& raw() { return *body_; }
    void apply(const D6OChange& c) {
        require(c.id==config.id && !c.reserved,"Body: invalid change header");
        auto& b=*body_;
        switch(c.action) {
            case D6O_POSE:
            case D6O_KINEMATIC_TARGET: {
                require(c.action==D6O_POSE || target_,"Body: target requires a kinematic body");
                const btTransform t=transformOf(c.pose);
                // A teleport resets interpolation. For a prescribed target,
                // retain the prior accepted pose for Bullet's velocity solve.
                const btTransform previous=b.getInterpolationWorldTransform();
                b.setCenterOfMassTransform(t);
                b.setInterpolationWorldTransform(c.action==D6O_POSE ? t : previous);
                if(target_) target_->next=t;
                if(config.mass || target_) wake();
                break;
            }
            case D6O_VELOCITY:
            case D6O_FORCE:
            case D6O_IMPULSE: {
                require(config.mass>0,"Body: dynamic body required");
                const btVector3 v=vectorOf(c.linear),w=vectorOf(c.angular);
                if(c.action==D6O_VELOCITY) {
                    b.setLinearVelocity(v);
                    b.setAngularVelocity(w);
                } else if(c.action==D6O_FORCE) {
                    require(finite3(b.getTotalForce()+v)&&finite3(b.getTotalTorque()+w),"Body: load overflow");
                    b.applyCentralForce(v);
                    b.applyTorque(w);
                } else {
                    require(finite3(b.getLinearVelocity()+v*b.getInvMass()) &&
                            finite3(b.getAngularVelocity()+b.getInvInertiaTensorWorld()*w),"Body: impulse overflow");
                    b.applyCentralImpulse(v);
                    b.applyTorqueImpulse(w);
                }
                wake();
                break;
            }
            case D6O_MASS: {
                require(config.mass>0 && c.mass>0,"Body: mass edit requires positive old and new mass");
                const btVector3 inertia=inertiaOf(c.mass,c.inertia);
                require(finite3(b.getGravity()*c.mass),"Body: gravity load overflow");
                b.setMassProps(c.mass,inertia);
                b.updateInertiaTensor();
                config.mass=c.mass;
                config.inertia=c.inertia;
                wake();
                break;
            }
            case D6O_CLEAR: b.clearForces(); break;
            case D6O_WAKE:
                require(config.mass>0 || target_,"Body: cannot wake static body");
                wake();
                break;
            case D6O_SLEEP:
                require(config.mass>0,"Body: only a dynamic body can sleep");
                b.setLinearVelocity(btVector3(0,0,0));
                b.setAngularVelocity(btVector3(0,0,0));
                b.clearForces();
                b.forceActivationState(ISLAND_SLEEPING);
                break;
            default: throw std::invalid_argument("Body: unknown action");
        }
    }
    void read(D6OState& out) const {
        const auto& b=*body_;
        out.version=D6X_ABI_V2;
        out.size=sizeof(out);
        out.id=config.id;
        out.pose=value(b.getCenterOfMassTransform());
        for(int i=0;i<3;i++)out.basis[i]=value(b.getCenterOfMassTransform().getBasis().getColumn(i));
        out.interpolation=value(b.getInterpolationWorldTransform());
        out.linear=value(b.getLinearVelocity());
        out.angular=value(b.getAngularVelocity());
        out.force=value(b.getTotalForce());
        out.torque=value(b.getTotalTorque());
        out.interpolation_linear=value(b.getInterpolationLinearVelocity());
        out.interpolation_angular=value(b.getInterpolationAngularVelocity());
        out.inverse_mass=b.getInvMass();
        out.inverse_inertia=value(b.getInvInertiaDiagLocal());
        out.activation=b.getActivationState();
    }
};
