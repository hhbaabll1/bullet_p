#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>
#include <d6adapter/world.hpp>
#include <BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h>
#include <cmath>
#include <vector>

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
namespace detail {

// This solver participates only in the host's regular SI island dispatch.
// Its temporary row numbers have meaning only between setup and finish.
class CacheSolver final : public btSequentialImpulseConstraintSolver {
    using Base=btSequentialImpulseConstraintSolver;
    struct Entry {
        btTypedConstraint* owner;
        int pool,index;
        btScalar seed;
    };
    World& world_;
    std::vector<Entry> entries_;
    struct Delta {
        int body;
        btVector3 linear,angular;
    };
    std::vector<Delta> pending_;
    std::vector<unsigned> slots_;

    static bool finite(const btVector3& v) {
        return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
    }

    bool stageBody(int id,const btVector3& normal,const btVector3& angular,
                   btScalar factor,btScalar impulse,bool scalar) {
        if (id<0 || id>=m_tmpSolverBodyPool.size()) return false;
        const auto& body=m_tmpSolverBodyPool[id];
        if (!body.m_originalBody) return true;
        // Keep the index storage across islands. Validate a stale slot against
        // the current dense list instead of clearing an entire body-sized map.
        if (unsigned(id)>=slots_.size()) slots_.resize(m_tmpSolverBodyPool.size());
        auto& slot=slots_[id];
        if (slot>=pending_.size() || pending_[slot].body!=id) {
            slot=unsigned(pending_.size());
            // Native contact warm starts may already have contributed here.
            pending_.push_back(Delta{id,body.getDeltaLinearVelocity(),body.getDeltaAngularVelocity()});
        }
        auto& d=pending_[slot];
        const btVector3 linear=normal*body.internalGetInvMass();
        if (scalar) {
            // Same operation order as btSolverBody::internalApplyImpulse.
            d.linear+=linear*factor*impulse*body.m_linearFactor;
            d.angular+=angular*(impulse*body.m_angularFactor);
        } else {
            // Bullet's generic SIMD kernel directly uses the factors already
            // present in invMass and angularComponent, even for partial masks.
            d.linear+=linear*impulse;
            d.angular+=angular*impulse;
        }
        return finite(d.linear) && finite(d.angular);
    }

    void locate(btTypedConstraint** joints,int count) {
        // convertJoints emits contiguous blocks in the input order. Only
        // compare originalContactPoint with the known joint. Never dereference
        // the untyped field or look in the contact/friction row pools.
        if (!joints || m_tmpConstraintSizesPool.size()!=count) return;
        int first=0;
        for (int i=0;i<count;++i) {
            auto* owner=joints[i];
            const int n=m_tmpConstraintSizesPool[i].m_numConstraintRows;
            if (n<0 || n>m_tmpSolverNonContactConstraintPool.size()-first) {
                entries_.clear();
                return;
            }
            if (owner && (owner->getConstraintType()==PHYSX_D6_CONSTRAINT_TYPE ||
                          owner->getConstraintType()==PHYSX_CUSTOM_CONSTRAINT_TYPE)) {
                for (int j=0;j<n;++j) {
                    const auto& row=m_tmpSolverNonContactConstraintPool[first+j];
                    if (row.m_originalContactPoint==owner && row.m_frictionIndex==j)
                        entries_.push_back(Entry{owner,first+j,j,0});
                }
            }
            first+=n;
        }
    }

    bool stageSeeds(btScalar dt) {
        pending_.clear();
        const bool scalarKernel=getActiveConstraintRowSolverGeneric()==getScalarConstraintRowSolverGeneric();
        for (auto& e:entries_) {
            const auto& row=m_tmpSolverNonContactConstraintPool[e.pool];
            btScalar seed=0;
            if (!world_.seedFor(e.owner,e.index,dt,seed)) continue;
            if (!std::isfinite(seed) || !(row.m_lowerLimit<=row.m_upperLimit) ||
                btScalar(row.m_appliedImpulse)!=0) return false;
            seed=btClamped(seed,row.m_lowerLimit,row.m_upperLimit);
            if (!seed) continue;
            if (!std::isfinite(seed) || !std::isfinite(row.m_jacDiagABInv) ||
                !(row.m_jacDiagABInv>0)) return false;
            // A nonzero mass offset on either side selects the host's scalar
            // extension row kernel for both bodies, regardless of SOLVER_SIMD.
            auto* ext=dynamic_cast<btBackendPreparation*>(e.owner);
            auto* p=ext?ext->prepared1D(e.index):nullptr;
            const auto* program=p && p->ready && p->program.run?&p->program:nullptr;
            const bool scalar=program || scalarKernel || row.m_linearResponseOffsetA!=0 || row.m_linearResponseOffsetB!=0;
            if (!stageBody(row.m_solverBodyIdA,row.m_contactNormal1,row.m_angularComponentA,
                           program?program->scale[0]:1+row.m_linearResponseOffsetA,seed,scalar) ||
                !stageBody(row.m_solverBodyIdB,row.m_contactNormal2,row.m_angularComponentB,
                           program?program->scale[1]:1+row.m_linearResponseOffsetB,seed,scalar)) return false;
            e.seed=seed;
        }
        for (const auto& d:pending_) {
            const auto& body=m_tmpSolverBodyPool[d.body];
            if (!finite(body.m_linearVelocity+d.linear+body.m_externalForceImpulse) ||
                !finite(body.m_angularVelocity+d.angular+body.m_externalTorqueImpulse)) return false;
        }
        return true;
    }

    btScalar solveGroupCacheFriendlySetup(btCollisionObject** bodies,int numBodies,
        btPersistentManifold** manifolds,int numManifolds,btTypedConstraint** joints,int count,
        const btContactSolverInfo& info,btIDebugDraw* debug) override {
        entries_.clear();
        const btScalar result=Base::solveGroupCacheFriendlySetup(bodies,numBodies,manifolds,
            numManifolds,joints,count,info,debug);
        if (!world_.stepping_ || world_.handles_.empty() || !count) return result;
        try { locate(joints,count); } catch (...) { entries_.clear(); return result; }
        if (entries_.empty() || !(info.m_solverMode & SOLVER_USE_WARMSTARTING)) return result;
        // No solver state changes until the whole group has passed. A rejected
        // or unallocatable group still collects fresh totals from its cold solve.
        bool ready=false;
        try { ready=stageSeeds(info.m_timeStep); } catch (...) { ready=false; }
        if (!ready) {
            for (auto& e:entries_) e.seed=0;
            return result;
        }
        for (const auto& d:pending_) {
            auto& body=m_tmpSolverBodyPool[d.body];
            body.internalGetDeltaLinearVelocity()=d.linear;
            body.internalGetDeltaAngularVelocity()=d.angular;
        }
        for (const auto& e:entries_) if (e.seed)
            m_tmpSolverNonContactConstraintPool[e.pool].m_appliedImpulse=e.seed;
        return result;
    }

    btScalar solveGroupCacheFriendlyFinish(btCollisionObject** bodies,int numBodies,
                                          const btContactSolverInfo& info) override {
        // The base finish writes the original feedback and clears the pools.
        // Capture even cold rows so their first solve can seed the next step.
        for (const auto& e:entries_) {
            const auto& row=m_tmpSolverNonContactConstraintPool[e.pool];
            world_.collectImpulse(e.owner,e.index,btScalar(row.m_appliedImpulse),info.m_timeStep,e.seed);
        }
        entries_.clear();
        return Base::solveGroupCacheFriendlyFinish(bodies,numBodies,info);
    }

public:
    explicit CacheSolver(World& world):world_(world) {}
};

} // namespace detail

D6Status World::enablePgsCache() {
    if (started_ || stepping_ || getConstraintLifecycle().busy() || cacheSolver_ ||
        getNumConstraints() || !handles_.empty()) return D6_BUSY;
    // The host setter releases its owned solver. Never displace an application
    // solver, or try to swap a previously used solver back into the world.
    if (!m_ownsConstraintSolver) return D6_UNSUPPORTED;
    try { cacheSolver_.reset(new detail::CacheSolver(*this)); }
    catch (...) { return D6_INTERNAL; }
    if (!cacheSolver_) return D6_INTERNAL;
    btDiscreteDynamicsWorld::setConstraintSolver(cacheSolver_.get());
    return D6_OK;
}
}
} // namespace d6
