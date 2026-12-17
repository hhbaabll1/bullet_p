#pragma once
#include <BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h>
#include <BulletDynamics/ConstraintSolver/btTypedConstraint.h>
#include <BulletCollision/NarrowPhaseCollision/btPersistentManifold.h>
#include <vector>

// Tests only. Observe the actual Bullet pools immediately after each base SI
// sweep, before finish writes feedback and clears the rows. Never run a second
// iteration, inject rows, change a bound or touch the velocity accumulators.
namespace observe {
struct Sweep {
    int iteration=0,shared=-1,drives=0,joints=0,normals=0,tangents=0,retained=0;
    btVector3 drive{0,0,0},joint{0,0,0},normal{0,0,0},friction{0,0,0};
    btVector3 delta{0,0,0};
};

class Probe final : public btSequentialImpulseConstraintSolver {
    using SI=btSequentialImpulseConstraintSolver;
    const btTypedConstraint* d6_=nullptr;
    const btTypedConstraint* native_=nullptr;
    const btRigidBody* shared_=nullptr;
    const btRigidBody* other_=nullptr;
    bool tracing_=false;
    // With Bullet's non-interleaved friction, each lateral row is clamped
    // against this sweep's positive normal. If the point unloads, SI skips
    // the lateral update. Check the retained value against the previous sweep.
    std::vector<btScalar> previous_;
    std::vector<bool> loaded_;

    int body(const btSolverConstraint& row,const btRigidBody* body) const {
        const int a=row.m_solverBodyIdA,b=row.m_solverBodyIdB;
        if (a<0 || b<0 || a>=m_tmpSolverBodyPool.size() || b>=m_tmpSolverBodyPool.size()) return -1;
        if (m_tmpSolverBodyPool[a].m_originalBody==body) return a;
        if (m_tmpSolverBodyPool[b].m_originalBody==body) return b;
        return -1;
    }
    btVector3 impulse(Sweep& s,const btSolverConstraint& row) {
        const int id=body(row,shared_);
        if (id<0 || (s.shared>=0 && s.shared!=id)) valid=false;
        s.shared=id;
        const auto& axis=id==row.m_solverBodyIdA?row.m_contactNormal1:row.m_contactNormal2;
        return axis*btScalar(row.m_appliedImpulse);
    }
    void capture(int i,btPersistentManifold** manifolds,int nm) {
        Sweep s;
        s.iteration=i;
        for (int k=0;k<m_tmpSolverNonContactConstraintPool.size();++k) {
            const auto& r=m_tmpSolverNonContactConstraintPool[k];
            if (r.m_originalContactPoint==d6_) {
                ++s.drives;
                s.drive+=impulse(s,r);
            } else if (native_ && r.m_originalContactPoint==native_) {
                if (body(r,other_)<0) valid=false;
                ++s.joints;
                s.joint+=impulse(s,r);
            } else valid=false;
        }
        for (int k=0;k<m_tmpSolverContactConstraintPool.size();++k) {
            const auto& r=m_tmpSolverContactConstraintPool[k];
            bool found=false;
            for (int m=0;m<nm;++m) {
                auto& p=*manifolds[m];
                if (!((p.getBody0()==shared_ && p.getBody1()==other_) ||
                      (p.getBody1()==shared_ && p.getBody0()==other_))) continue;
                for (int j=0;j<p.getNumContacts();++j)
                    if (&p.getContactPoint(j)==r.m_originalContactPoint) found=true;
            }
            if (!found) valid=false;
            ++s.normals;
            s.normal+=impulse(s,r);
        }
        const auto nf=m_tmpSolverContactFrictionConstraintPool.size();
        if (i==0) { previous_.assign(nf,0); loaded_.assign(nf,false); }
        if (nf!=int(previous_.size())) { valid=false; return; }
        int retainedPoint=-1;
        for (int k=0;k<nf;++k) {
            const auto& r=m_tmpSolverContactFrictionConstraintPool[k];
            const int n=r.m_frictionIndex;
            if (n<0 || n>=s.normals) valid=false;
            else {
                const auto& linked=m_tmpSolverContactConstraintPool[n];
                if (k<linked.m_frictionIndex || k>=linked.m_frictionIndex+2 ||
                    r.m_solverBodyIdA!=linked.m_solverBodyIdA || r.m_solverBodyIdB!=linked.m_solverBodyIdB)
                    valid=false;
                const btScalar normal=linked.m_appliedImpulse;
                const btScalar tangent=r.m_appliedImpulse;
                if (normal>0) {
                    if (!(btFabs(tangent)<=normal*r.m_friction+btScalar(1e-6))) valid=false;
                    loaded_[k]=true;
                } else {
                    if (normal!=0 || tangent!=previous_[k]) valid=false;
                    if (btFabs(tangent)>btScalar(1e-5) && retainedPoint!=n) {
                        if (!loaded_[k]) valid=false;
                        retainedPoint=n;
                        ++s.retained;
                    }
                }
                previous_[k]=tangent;
            }
            ++s.tangents;
            s.friction+=impulse(s,r);
        }
        if (s.shared>=0) s.delta=m_tmpSolverBodyPool[s.shared].m_deltaLinearVelocity;
        if (s.shared<0 || !s.drives || i!=int(sweeps.size())) valid=false;
        sweeps.push_back(s);
    }
    btScalar solveSingleIteration(int i,btCollisionObject** b,int nb,btPersistentManifold** m,int nm,
                                  btTypedConstraint** c,int nc,const btContactSolverInfo& info,
                                  btIDebugDraw* debug) override {
        const auto residual=SI::solveSingleIteration(i,b,nb,m,nm,c,nc,info,debug);
        if (tracing_) capture(i,m,nm);
        return residual;
    }
public:
    int groups=0;
    bool valid=true;
    std::vector<Sweep> sweeps;
    void start(const btTypedConstraint* d6,const btTypedConstraint* native,
               const btRigidBody& shared,const btRigidBody& other) {
        d6_=d6; native_=native; shared_=&shared; other_=&other;
        groups=0; valid=true; sweeps.clear();
    }
    btScalar solveGroup(btCollisionObject** b,int nb,btPersistentManifold** m,int nm,
                        btTypedConstraint** c,int nc,const btContactSolverInfo& info,
                        btIDebugDraw* debug,btDispatcher* dispatcher) override {
        int drives=0,joints=0;
        for (int j=0;j<nc;++j) {
            if (c[j]==d6_) ++drives;
            if (native_ && c[j]==native_) ++joints;
        }
        tracing_=drives!=0;
        if (tracing_) {
            ++groups;
            if (drives!=1 || joints!=int(native_!=nullptr) || nc!=drives+joints) valid=false;
        } else if (joints || nm) valid=false;
        const auto result=SI::solveGroup(b,nb,m,nm,c,nc,info,debug,dispatcher);
        tracing_=false;
        return result;
    }
};
}
