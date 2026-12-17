// GNU/ELF test-only wrapper around the mixed world's real SI sweep.
#include "three_watch.hpp"
#include <BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h>
#include <BulletDynamics/Dynamics/btRigidBody.h>
#include <cmath>

namespace {
using SI=btSequentialImpulseConstraintSolver;
using three::observer;

// Form inherited member pointers here, then apply them to the actual SI
// base subobject. The host's internal solver is never cast to Access.
struct Access : SI {
    static bool velocities(const SI& si,three::Vel& out) {
        const auto& pool=si.*(&Access::m_tmpSolverBodyPool);
        for (int k=0;k<3;++k) {
            int count=0;
            for (int i=0;i<pool.size();++i) {
                const auto& b=pool[i];
                if (b.m_originalBody!=observer.bodies[k]) continue;
                ++count;
                out.v[k]=(b.m_linearVelocity+b.m_externalForceImpulse+b.m_deltaLinearVelocity).x();
                out.w[k]=(b.m_angularVelocity+b.m_externalTorqueImpulse+b.m_deltaAngularVelocity).x();
            }
            if (count!=1 || !std::isfinite(out.v[k]) || !std::isfinite(out.w[k])) return false;
        }
        return true;
    }

    static bool rows(const SI& si,three::Sweep& sample) {
        const auto& pool=si.*(&Access::m_tmpSolverBodyPool);
        const auto& joints=si.*(&Access::m_tmpSolverNonContactConstraintPool);
        if ((si.*(&Access::m_tmpSolverContactConstraintPool)).size() ||
            (si.*(&Access::m_tmpSolverContactFrictionConstraintPool)).size() ||
            (si.*(&Access::m_tmpSolverContactRollingFrictionConstraintPool)).size()) return false;
        for (int i=0;i<joints.size();++i) {
            const auto& row=joints[i];
            const int a=row.m_solverBodyIdA,b=row.m_solverBodyIdB;
            if (a<0 || b<0 || a>=pool.size() || b>=pool.size() || a==b) return false;
            const auto* first=pool[a].m_originalBody;
            const auto* second=pool[b].m_originalBody;
            if (first!=observer.bodies[0] && second!=observer.bodies[0]) return false;
            const auto* other=first==observer.bodies[0]?second:first;
            if (observer.native && row.m_originalContactPoint==observer.native) {
                if (other!=observer.bodies[1]) return false;
                ++sample.nativeRows;
            } else if (observer.drive && row.m_originalContactPoint==observer.drive) {
                // Bullet maps the world endpoint to its fixed solver slot.
                if (other!=nullptr) return false;
                ++sample.driveRows;
            } else return false;
        }
        return sample.nativeRows>0;
    }
};

bool inputs(btCollisionObject** bodies,int nb,btTypedConstraint** joints,int nc,int driveRows) {
    if (!bodies || nb!=3 || !joints || !observer.native || observer.native==observer.drive) return false;
    for (int k=0;k<3;++k) {
        if (!observer.bodies[k]) return false;
        for (int j=0;j<k;++j) if (observer.bodies[j]==observer.bodies[k]) return false;
        int count=0;
        for (int i=0;i<nb;++i) if (bodies[i]==observer.bodies[k]) ++count;
        if (count!=1) return false;
    }
    int native=0,drive=0;
    for (int i=0;i<nc;++i) {
        if (joints[i]==observer.native) ++native;
        else if (observer.drive && joints[i]==observer.drive) ++drive;
        else return false;
    }
    return native==1 && drive==int(driveRows>0);
}
}

extern "C" {
btScalar actualSweep(SI*,int,btCollisionObject**,int,btPersistentManifold**,int,
                     btTypedConstraint**,int,const btContactSolverInfo&,btIDebugDraw*) asm("__real_" D6_SI_SWEEP);
btScalar watchSweep(SI*,int,btCollisionObject**,int,btPersistentManifold**,int,
                    btTypedConstraint**,int,const btContactSolverInfo&,btIDebugDraw*) asm("__wrap_" D6_SI_SWEEP);

btScalar watchSweep(SI* self,int iteration,btCollisionObject** bodies,int nb,
                    btPersistentManifold** manifolds,int nm,btTypedConstraint** joints,int nc,
                    const btContactSolverInfo& info,btIDebugDraw* debug) {
    three::Sweep sample{};
    sample.iteration=iteration;
    if (!Access::velocities(*self,sample.before) || !Access::rows(*self,sample) ||
        nm!=0 || !inputs(bodies,nb,joints,nc,sample.driveRows)) observer.valid=false;
    const auto result=actualSweep(self,iteration,bodies,nb,manifolds,nm,joints,nc,info,debug);
    if (!Access::velocities(*self,sample.after)) observer.valid=false;
    observer.rounds.push_back(sample);
    return result;
}
}
