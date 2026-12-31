#pragma once
#include <d6x/host.h>
#include <BulletDynamics/Dynamics/btRigidBody.h>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

namespace d6space {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
static_assert(D6_HOST_BYTES==sizeof(btScalar), "host precision mismatch");
struct Point {
    double x, y, z;
    static Point from(const btVector3& v) noexcept { return {v.x(),v.y(),v.z()}; }
};
using Anchors = std::array<std::optional<Point>,2>;

// Choose one immutable origin before registering anything. The physical world
// stays in these coordinates for its lifetime, including interpolation and
// all cached rows. Only the application boundary handles absolute positions.
class Origin final {
    const Point origin_;
    template<class T> static T checked(double x) {
        if(!std::isfinite(x) || std::abs(x)>double(std::numeric_limits<T>::max()))
            throw std::range_error("D6 world position out of range");
        return static_cast<T>(x);
    }
    Point delta(Point p) const {
        return {checked<double>(p.x-origin_.x),checked<double>(p.y-origin_.y),
                checked<double>(p.z-origin_.z)};
    }
public:
    explicit Origin(Point p):origin_{checked<double>(p.x),checked<double>(p.y),checked<double>(p.z)} {}
    static Origin at(const btRigidBody& reference) {
        return Origin(Point::from(reference.getCenterOfMassPosition()));
    }
    Point origin() const noexcept { return origin_; }
    btVector3 local(Point absolute) const {
        const auto p=delta(absolute);
        return {checked<btScalar>(p.x),checked<btScalar>(p.y),checked<btScalar>(p.z)};
    }
    Point absolute(const btVector3& localPoint) const {
        return {checked<double>(origin_.x+localPoint.x()),checked<double>(origin_.y+localPoint.y()),
                checked<double>(origin_.z+localPoint.z())};
    }
    Point position(const btRigidBody& body) const { return absolute(body.getCenterOfMassPosition()); }
    btTransform localTransform(const btTransform& world) const {
        return btTransform(world.getBasis(),local(Point::from(world.getOrigin())));
    }
    btTransform worldTransform(const btTransform& pose) const {
        auto v=absolute(pose.getOrigin());
        return btTransform(pose.getBasis(),btVector3(checked<btScalar>(v.x),checked<btScalar>(v.y),
                                                    checked<btScalar>(v.z)));
    }
    // Convert an existing, detached COM and interpolation pair exactly once.
    // A motion state must already operate in the scene's local coordinates.
    void importBody(btRigidBody& body) const {
        if(body.isInWorld() || body.getBroadphaseHandle() || body.getMotionState())
            throw std::logic_error("import a detached body without a motion state");
        const auto pose=localTransform(body.getCenterOfMassTransform());
        const auto interp=localTransform(body.getInterpolationWorldTransform());
        body.setWorldTransform(pose);
        body.setInterpolationWorldTransform(interp);
    }
    // Supply position before conversion to btScalar, even on a float host.
    void place(btRigidBody& body,Point absoluteCOM) const {
        if(body.isInWorld() || body.getBroadphaseHandle() || body.getMotionState())
            throw std::logic_error("place a detached body without a motion state");
        btTransform pose=body.getCenterOfMassTransform();
        pose.setOrigin(local(absoluteCOM));
        body.setCenterOfMassTransform(pose);
        body.setInterpolationWorldTransform(pose);
    }
    // Convert a fresh absolute descriptor for create/update. Pass precise
    // world anchors before packing into D6Pose. Never re-encode host.get().
    D6XJointV2 joint(const D6XJointV2& input,const Anchors& anchors={}) const {
        D6XJointV2 result=input;
        for(int k=0;k<2;++k){
            if(input.frame_space[k]>D6X_FRAME_WORLD)
                throw std::invalid_argument("unknown endpoint frame");
            // D6Adapter normalizes a null body to the fixed world, even with a default tag.
            if(input.bodies[k] && input.frame_space[k]!=D6X_FRAME_WORLD){
                if(anchors[k])throw std::invalid_argument("absolute override on a local frame");
                continue;
            }
            auto& v=result.desc.frame[k].p;
            const Point d=delta(anchors[k] ? *anchors[k] : Point{v.x,v.y,v.z});
            v.x=checked<float>(d.x);v.y=checked<float>(d.y);v.z=checked<float>(d.z);
        }
        return result;
    }
    Point worldAnchor(const D6XJointV2& localJoint,unsigned k) const {
        if(k>1 || localJoint.frame_space[k]>D6X_FRAME_WORLD ||
           (localJoint.bodies[k] && localJoint.frame_space[k]!=D6X_FRAME_WORLD))
            throw std::invalid_argument("expected world anchor");
        const auto& v=localJoint.desc.frame[k].p;
        return absolute(btVector3(v.x,v.y,v.z));
    }
};
} // precision
} // d6space
