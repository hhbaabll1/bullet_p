#pragma once
#include <cstdint>
class btPhysXTgsDynamicsWorld;
namespace d6block {
// Opt-in is limited to one synchronous world on the calling thread.
// Use the matching D6Adapter host archive and the same scalar ABI.
struct Counts {
    std::uint64_t steps=0, blocks=0, siRows=0, tgsRows=0;
    std::uint64_t positionVisits=0, velocityVisits=0, restores=0;
};
class Scope final {
    const btPhysXTgsDynamicsWorld* world_;
    Scope* previous_;
    static Scope*& top() noexcept;
public:
    Counts counts{};
    explicit Scope(const btPhysXTgsDynamicsWorld& world) noexcept
        : world_(&world), previous_(top()) { top()=this; }
    ~Scope() { top()=previous_; }
    Scope(const Scope&)=delete;
    Scope& operator=(const Scope&)=delete;
    static Counts* active(const btPhysXTgsDynamicsWorld* w) noexcept {
        auto p=top();
        return p && p->world_==w ? &p->counts : nullptr;
    }
};
} // namespace d6block
