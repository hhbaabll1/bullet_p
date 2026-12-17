#pragma once
#include "world.hpp"
#include <BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h>

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
// Zero denotes the fixed world endpoint. Actor IDs are application-owned.
struct BodyBinding { uint64_t id; btRigidBody* body; };

// Sidecar for the registered external D6 graph at a completed step boundary.
// Bind matching rigid bodies before restoring. This handle owns the recovered
// joints and links. Destroy it or call clear() before releasing those bodies.
class Checkpoint {
    std::shared_ptr<detail::RestoreGroup> group_;
public:
    Checkpoint()=default;
    Checkpoint(const Checkpoint&)=delete;
    Checkpoint& operator=(const Checkpoint&)=delete;
    ~Checkpoint();
    static D6Status save(const char* path,World&,const std::vector<BodyBinding>&);
    D6Status restore(const char* path,const Session&,World&,const std::vector<BodyBinding>&);
    Joint* find(uint64_t id) const noexcept;
    btPhysXCouplingConstraint* coupling(size_t index) const noexcept;
    size_t size() const noexcept;
    size_t couplingCount() const noexcept;
    D6Status clear() noexcept;
};
}
}
