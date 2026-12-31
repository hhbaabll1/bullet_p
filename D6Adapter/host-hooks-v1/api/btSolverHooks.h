// Optional rigid-joint solver hooks. Bullet zlib license. New extension, 2026.
#ifndef BT_SOLVER_HOOKS_H
#define BT_SOLVER_HOOKS_H
#include "LinearMath/btVector3.h"
#include <stdint.h>
class btTypedConstraint;
class btPhysXTgsDynamicsWorld;
namespace btHook { struct Batch; }

enum btSolverHookBackend { BT_HOOK_SI=1, BT_HOOK_TGS=2 };
enum btSolverHookStage { BT_HOOK_SINGLE=0, BT_HOOK_POSITION=1, BT_HOOK_VELOCITY=2 };
enum btSolverHookPoint { BT_HOOK_PREPARED=1, BT_HOOK_PHASE, BT_HOOK_BEFORE, BT_HOOK_AFTER, BT_HOOK_WRITEBACK };
struct btSolverRowKey {
    uint64_t owner,row;
    btSolverRowKey(uint64_t a=0,uint64_t b=0):owner(a),row(b){}
};
struct btSolverEvent {
    int kind,backend,phase,iteration;
    unsigned substep,group;
    btScalar dt;
    bool nativeFloat,interleaved;
};
struct btSolverRowSample {
    btSolverRowKey key;
    int source;
    btVector3 linear[2],angular[2],velocity[2],spin[2];
    btVector3 deltaVelocity[2],deltaSpin[2]; // SI solver increments only
    btScalar impulse,lower,upper,rhs,cfm,diagonal,velocityMultiplier;
    btSolverRowSample():source(-1),impulse(0),lower(0),upper(0),rhs(0),cfm(0),diagonal(0),velocityMultiplier(0){
        for(int k=0;k<2;k++){linear[k].setZero();angular[k].setZero();velocity[k].setZero();spin[k].setZero();}
        for(int k=0;k<2;k++){deltaVelocity[k].setZero();deltaSpin[k].setZero();}
    }
};
// Copyable token, valid only during the current batch callback on its thread.
// No solver-owned array or object address is returned by this view.
class btSolverBatch {
    uint64_t m_token;
    explicit btSolverBatch(uint64_t token):m_token(token){}
    friend struct btHook::Batch;
public:
    btSolverBatch():m_token(0){}
    bool valid() const;
    int size() const;
    bool read(int index,btSolverRowSample& out) const;
    // One bounded initial total per row, in PREPARED only. A failed edit
    // rejects the callback batch, even if the caller ignores false.
    bool seed(int index,btScalar total) const;
    // Override only this row in this group. Selection is permitted during
    // PREPARED or PHASE. Reset on every group, never stored on a constraint.
    bool select(int index,bool custom=true) const;
};

class btSolverHooks {
public:
    virtual ~btSolverHooks() {}
    // Identify by object and provider row ordinal before backend sorting.
    // Use application-owned stable IDs. (0,0) opts a row out.
    virtual btSolverRowKey identify(const btTypedConstraint&,int source)=0;
    virtual bool batch(const btSolverEvent&,const btSolverBatch&)=0;
    // Selected rows only. Supply the new accumulated impulse. The host
    // validates it and applies the difference through the real mass response.
    virtual bool solve(const btSolverEvent&,const btSolverRowSample&,btScalar&){return false;}
    // Notification after the virtual world step, including external preflight.
    virtual void complete(bool,int){}
};
int btStepWithSolverHooks(btPhysXTgsDynamicsWorld&,btSolverHooks&,btScalar dt,int maxSubSteps=1,
                          btScalar fixedDt=btScalar(1.)/btScalar(60.));
// For existing step drivers: synchronously advance this world on this thread.
// The driver must return -1 on failure or its nonnegative step count.
int btRunWithSolverHooks(btPhysXTgsDynamicsWorld&,btSolverHooks&,int (*driver)(void*),void* data);
#endif
