// Host-only implementation. Bullet zlib license. New extension, 2026.
#ifndef BT_SOLVER_HOOKS_INTERNAL_H
#define BT_SOLVER_HOOKS_INTERNAL_H
#include "btSolverHooks.h"
#include "LinearMath/btAlignedObjectArray.h"
#include <vector>
#include <map>
#include <set>
#include <functional>
#include <utility>
class btConstraintSolver;
class btSolverBody;
class btSolverConstraint;
struct btContactSolverInfo;
namespace btHook {
struct Abort {const char* reason;};
[[noreturn]] inline void fail(const char* why){throw Abort{why};}
struct Entry {
    const btTypedConstraint* owner=nullptr;
    btSolverRowSample row;
    bool custom=false,seeded=false;
    btScalar seed=0;
};
struct Batch {
    btSolverEvent event{};
    std::vector<Entry> rows;
    std::vector<int> visible;
    std::function<void()> refresh;
    bool rejected=false;
    void reset(int,btScalar,bool,bool);
    void add(const btTypedConstraint*,int);
    void clear();
    void prepared();
    void before(int,int);
    void after();
    void writeback();
    btScalar kernel(int);
    void emit(int);
};
struct Run {
    btPhysXTgsDynamicsWorld* world;
    btSolverHooks* hooks;
    btConstraintSolver* solver=nullptr;
    bool inside=false,mixed=false;
    int boundary=0;
    bool cpu=false,scaled=false;
    int siPhase=BT_HOOK_SINGLE;
    unsigned substep=0,group=0;
    Batch si;
    std::map<uint64_t,const btTypedConstraint*> owners;
    std::map<const btTypedConstraint*,uint64_t> names;
    std::set<std::pair<uint64_t,uint64_t>> keys;
    Run(btPhysXTgsDynamicsWorld* w,btSolverHooks* h):world(w),hooks(h){}
};
extern thread_local Run* current;
inline Run* forSolver(const btConstraintSolver* solver){
    return current && current->inside && current->solver==solver?current:nullptr;
}
inline Run* forWorld(const btPhysXTgsDynamicsWorld* w){
    return current && current->inside && current->world==w?current:nullptr;
}
void siBegin(Run&,btAlignedObjectArray<btSolverBody>&,btAlignedObjectArray<btSolverConstraint>&,const btContactSolverInfo&,bool);
void siFinish(Run&);
}
#endif
