#pragma once
#include <d6l/host.hpp>
#include <d6adapter/joint.hpp>
#include <BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h>
#include <memory>
#include <vector>
#define D6A_ABI_V2 UINT32_C(0x00020000)
namespace d6x {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
struct TreeStats {
    uint64_t committed=0,rejected=0,rolledBack=0;
    bool protectedSteps=false,poisoned=false;
};
// The Bullet world owns its registered views. Keep bodies, trees and solver
// alive until detached. Calls are confined to the binding thread.
class TreeWorld final : public btPhysXArticulationDynamicsWorld {
    struct Impl;
    std::shared_ptr<Impl> ctx_;
    template<class F> D6Status access(F) noexcept;
    template<class F> D6Status use(D6XHandle,F) noexcept;
public:
    using btPhysXArticulationDynamicsWorld::btPhysXArticulationDynamicsWorld;
    ~TreeWorld() override;
    TreeWorld(const TreeWorld&)=delete;
    TreeWorld& operator=(const TreeWorld&)=delete;
    static uint32_t version() noexcept;
    D6Status bind(D6XHandle session) noexcept;
    D6Status defaults(d6::Parameters&) noexcept;
    D6Status create(uint64_t id,d6::ArticulationEndpoint,d6::ArticulationEndpoint,
                    const d6::Parameters&,d6::Backend,D6XHandle&) noexcept;
    D6Status parameters(D6XHandle,d6::Parameters&) noexcept;
    D6Status update(D6XHandle,const d6::Parameters&,d6::Backend) noexcept;
    D6Status reroute(D6XHandle,d6::Backend) noexcept;
    D6Status enable(D6XHandle,bool) noexcept;
    D6Status repair(D6XHandle) noexcept;
    D6Status sleep(D6XHandle) noexcept;
    D6Status wake(D6XHandle) noexcept;
    D6Status thresholds(D6XHandle,btScalar,btScalar) noexcept;
    D6Status capacity(D6XHandle,unsigned) noexcept;
    D6Status history(D6XHandle,std::vector<d6::ImpulseSample>&) noexcept;
    D6Status info(D6XHandle,d6::JointInfo&) noexcept;
    D6Status frame(D6XHandle,unsigned,d6::FrameSpace,D6Pose&) noexcept;
    D6Status rows(D6XHandle,D6InputV1&,D6BatchV1&) noexcept;
    D6Status destroy(D6XHandle) noexcept;
    // One reusable in-process checkpoint. Topology and configuration must match.
    D6Status save() noexcept;
    D6Status restore() noexcept;
    D6Status protect(bool) noexcept;
    D6Status stats(TreeStats&) noexcept;
    // The optional read-only acceptance predicate requires protected steps.
    using Accept=bool (*)(void*,uint32_t);
    D6Status step(btScalar dt,uint32_t substeps=1,Accept accept=nullptr,void* user=nullptr) noexcept;
    int stepSimulation(btScalar dt,int maxSteps=1,btScalar fixed=btScalar(1)/60) override;
};
}
}
