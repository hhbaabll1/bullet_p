#pragma once
#include <BulletDynamics/Dynamics/btDiscreteDynamicsWorld.h>
#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace d6order {
struct Key {
    const btTypedConstraint* constraint;
    std::uint64_t id;
};
struct Counts {
    std::uint64_t islands=0, discrete=0, mixed=0, stale=0;
};
// This scope owns only the input permutation, not any world/constraint.
// Construct after completing registration. Keep topology unchanged until
// scope exit. The sorted list is the input to the existing backend grouping.
class Scope final {
    const btDiscreteDynamicsWorld* world_;
    std::vector<const btTypedConstraint*> registry_;
    std::vector<int> index_;
    static Scope*& top() noexcept;
    Scope* previous_;
public:
    Counts counts{};
    enum class Stage { islands, discrete, mixed };
    Scope(btDiscreteDynamicsWorld& world, std::vector<Key> keys)
      : world_(&world),previous_(top()) {
        const int n=world.getNumConstraints();
        if(keys.size()!=static_cast<std::size_t>(n))
            throw std::invalid_argument("one key per registered constraint required");
        std::unordered_map<const btTypedConstraint*,int> positions;
        registry_.reserve(n); index_.reserve(n); positions.reserve(n);
        for(int i=0;i<n;++i){
            const auto* c=world.getConstraint(i);
            if(!c || !positions.emplace(c,i).second)
                throw std::invalid_argument("ambiguous world registration");
            registry_.push_back(c);
        }
        std::sort(keys.begin(),keys.end(),[](const Key& a,const Key& b){return a.id<b.id;});
        std::uint64_t last=0;
        for(auto& key:keys){
            const auto it=positions.find(key.constraint);
            if(key.id==last || it==positions.end())
                throw std::invalid_argument("missing, zero, duplicate or foreign constraint key");
            last=key.id;
            index_.push_back(it->second);
            positions.erase(it);
        }
        top()=this;
    }
    Scope(const Scope&)=delete;
    Scope& operator=(const Scope&)=delete;
    ~Scope(){top()=previous_;}
    // Validate before reading cached indices. Stale lists are never followed.
    static const int* select(const btDiscreteDynamicsWorld* w,
          const btAlignedObjectArray<btTypedConstraint*>& live, Stage stage) noexcept {
        auto* scope=top();
        if(!scope || scope->world_!=w)return nullptr;
        const auto& expected=scope->registry_;
        if(expected.size()!=static_cast<std::size_t>(live.size())){
            ++scope->counts.stale;
            return nullptr;
        }
        for(int i=0;i<live.size();++i)if(expected[i]!=live[i]){
            ++scope->counts.stale;
            return nullptr;
        }
        if(stage==Stage::islands)++scope->counts.islands;
        if(stage==Stage::discrete)++scope->counts.discrete;
        if(stage==Stage::mixed)++scope->counts.mixed;
        return scope->index_.data();
    }
};
} // d6order
