"""Apply per-joint bias scheduling to the two existing SI iteration drivers."""


def _once(source: str, old: str, new: str) -> str:
    if source.count(old) != 1:
        raise ValueError("unexpected SI driver around " + old[:100])
    return source.replace(old, new)


# Both translation units share this helper. No change to the ABI or alignment
# of btSolverConstraint. Hold pool pointers only between setup and writeback.
_SWEEPS = r'''
#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>
#include <BulletDynamics/ConstraintSolver/btSolverConstraint.h>
#include <vector>

namespace btBackendDetail {
class PreparedSweeps {
    struct Row {
        btSolverConstraint* solver;
        btPrepared1D* state;
        bool position;
    };
    std::vector<Row> selected;
    int firstVelocity;
public:
    PreparedSweeps() : firstVelocity(0) {}

    void bind(btAlignedObjectArray<btSolverConstraint>& pool) {
        selected.clear();
        firstVelocity=0;
        // convertJoints emits contiguous rows for each owner. A shuffle only
        // permutes the index array. Resolve the owner once per block.
        btTypedConstraint* last=nullptr;
        btBackendPreparation* extension=nullptr;
        for (int i=0;i<pool.size();++i) {
            btSolverConstraint& row=pool[i];
            auto* owner=static_cast<btTypedConstraint*>(row.m_originalContactPoint);
            if (owner!=last) {
                last=owner;
                extension=dynamic_cast<btBackendPreparation*>(owner);
            }
            if (!extension) continue;
            auto* state=extension->prepared1D(row.m_frictionIndex);
            if (!state || !state->ready) continue;
            selected.push_back(Row{&row,state,true});
            if (state->positionSweeps>firstVelocity &&
                state->positionSweeps<row.m_overrideNumSolverIterations)
                firstVelocity=state->positionSweeps;
        }
    }
    bool mayConverge(int iteration) const { return iteration>=firstVelocity; }

    // Enter before solveSingleIteration, hence before any read-only observer
    // or custom kernel. The phase transition never resets accumulated impulses.
    void begin(int iteration,bool interleaved,bool position) {
        for (auto& e:selected) {
            auto& r=*e.solver;
            if (iteration>=r.m_overrideNumSolverIterations) continue;
            auto& p=*e.state;
            const bool pos=interleaved ? position :
                (p.positionSweeps==0 || iteration<p.positionSweeps);
            if (pos!=e.position) {
                r.m_rhs=pos?p.positionRhs:p.velocityRhs;
                e.position=pos;
            }
            if (pos) p.lastPositionRhs=r.m_rhs;
            else p.lastVelocityRhs=r.m_rhs;
        }
    }
    void finish(int iteration) {
        for (const auto& e:selected) {
            const auto& r=*e.solver;
            if (iteration>=r.m_overrideNumSolverIterations) continue;
            auto& p=*e.state;
            if (e.position) {
                ++p.positionCount;
                p.positionImpulse=btScalar(r.m_appliedImpulse);
            } else {
                ++p.velocityCount;
                p.velocityImpulse=btScalar(r.m_appliedImpulse);
            }
        }
    }
};
}
'''


def transform(s: str) -> str:
    """Ordinary SI keeps SINGLE events. Each opted-in owner has its own split."""
    include = '#include "BulletDynamics/Dynamics/btRigidBody.h"\n'
    s = _once(s, include, include + _SWEEPS)
    loop = '\t\tfor (int iteration = 0; iteration < maxIterations; iteration++)'
    s = _once(s, loop, '\t\tbtBackendDetail::PreparedSweeps sweeps;\n'
                       '\t\tsweeps.bind(m_tmpSolverNonContactConstraintPool);\n' + loop)
    solve = ('\t\t\tm_leastSquaresResidual = solveSingleIteration(iteration, bodies, numBodies, '
             'manifoldPtr, numManifolds, constraints, numConstraints, infoGlobal, debugDrawer);')
    s = _once(s, solve, '\t\t\tsweeps.begin(iteration,false,true);\n' + solve +
              '\n\t\t\tsweeps.finish(iteration);')
    # A settled biased solve is not a convergence test for the upcoming
    # unbiased solve. Keep the original maximum and contact split-impulse pass.
    test = 'm_leastSquaresResidual <= infoGlobal.m_leastSquaresResidualThreshold'
    return _once(s, test, '(sweeps.mayConverge(iteration) && ' + test + ')')


def world(s: str) -> str:
    """Both mixed SI drivers call iterate(), including the CPU scene path."""
    include = '#include "BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h"\n'
    s = _once(s, include, include + _SWEEPS)
    member = '    const btPhysXTgsStep& m_tgsStep;'
    s = _once(s, member, member + '\n    btBackendDetail::PreparedSweeps m_preparedSweeps;')
    solve = '''        solveSingleIteration(iteration, bodies.size() ? &bodies[0] : 0,
            bodies.size(), manifolds.size() ? &manifolds[0] : 0,
            manifolds.size(), constraints.size() ? &constraints[0] : 0,
            constraints.size(), info, debug);'''
    return _once(s, solve, '''        if (!iteration) m_preparedSweeps.bind(m_tmpSolverNonContactConstraintPool);
        m_preparedSweeps.begin(iteration,true,m_tgsStep.isPositionIteration(iteration));
''' + solve + '\n        m_preparedSweeps.finish(iteration);')
