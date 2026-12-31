// Isolated generic 1D extension. No engine-specific joint types here.
#pragma once
#include <BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h>
struct btRowProgram {
    typedef btScalar (*Fn)(btRowProgram&,btSequentialImpulseConstraintSolver&,
                           btSolverBody&,btSolverBody&,const btSolverConstraint&);
    Fn run=nullptr;
    void* owner=nullptr;
    btScalar scale[2]={1,1};
    btScalar previous=0,total=0,residual=0;
    unsigned calls=0,mode=0,variant=0;
    bool groupScaled=false,failed=false;
};
struct btPreparedSeedSource {
    virtual bool applyPreparedSeed(const btRowProgram&,const btSolverConstraint&,
                                    btSolverBody&,btSolverBody&,btScalar) const=0;
protected:
    ~btPreparedSeedSource()=default;
};
struct btProgramSource {
    virtual ~btProgramSource() {}
    virtual bool groupScaled1D() const=0;
};
// Both ordinary and interleaved SI use the same non-contact pool loop.
// Scope is restricted to a single call. Nested worlds keep their own frame.
namespace btRowDetail {
struct Scope {
    const void* solver;
    btRowProgram* const* rows;
    Scope* previous;
    static Scope*& head(){ static thread_local Scope* current=nullptr;return current; }
    Scope(const void* s,btRowProgram* const* p):solver(s),rows(p),previous(head()){head()=this;}
    ~Scope(){head()=previous;}
    Scope(const Scope&)=delete;
    Scope& operator=(const Scope&)=delete;
    static btRowProgram* const* find(const void* s) {
        const auto* active=head();
        return active && active->solver==s ? active->rows : nullptr;
    }
};
}
unsigned btRowProgramVersion();
