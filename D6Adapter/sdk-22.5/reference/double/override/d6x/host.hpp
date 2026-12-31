#pragma once
#include <d6x/host.h>
#include <d6adapter/world.hpp>

namespace d6x {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
// Same-ABI, same-thread registration only. This IS the application's Bullet
// world. Add/remove bodies and non-D6 constraints as usual. Do not destroy
// any registered body before removing it. Do not destroy the world in a callback.
class World final : public d6::World {
    D6XHandle handle_=0;
#if D6_HOST_BYTES == 8
    void integrateTransforms(btScalar) override;
#endif
public:
    using d6::World::World;
    ~World() override;
    D6Status bind(D6XHandle& out) noexcept;
    D6Status track(btRigidBody& addedBody,D6XHandle& out) noexcept;
    D6Status untrack(D6XHandle body) noexcept;
    D6Status unbind() noexcept; // Refuses live external joints. Invalidates body tokens.
    void removeConstraint(btTypedConstraint*) override;
    void removeRigidBody(btRigidBody*) override;
};
}
}
