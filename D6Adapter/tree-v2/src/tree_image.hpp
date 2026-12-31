#pragma once
#include <memory>
#include <vector>
class btPhysXArticulationDynamicsWorld;
class btTypedConstraint;
// Kept private to the isolated, precision-matched pair of host archives.
struct D6TreeSnapshot {
    using World=btPhysXArticulationDynamicsWorld;
    virtual ~D6TreeSnapshot() {}
    virtual bool matches(World&) const=0;
    virtual void apply(World&) const=0;
    static void skipped(World&,std::vector<const btTypedConstraint*>&);
    static std::shared_ptr<D6TreeSnapshot> capture(World&);
};
