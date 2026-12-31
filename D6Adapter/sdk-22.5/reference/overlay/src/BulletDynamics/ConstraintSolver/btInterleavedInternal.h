#pragma once
#include "btBackendPreparation.h"
#include "btSolverHooksInternal.h"
#include "btSolverBody.h"
#include "btSolverConstraint.h"
#include "btTypedConstraint.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
namespace btModeOne {
extern thread_local const btTwo::Peers* pending;
struct Neighbours {
    const btTwo::Peers* prev;
    btTwo::Peers keys;
    Neighbours(btTypedConstraint** constraints,int count,btPersistentManifold** manifolds,int nm)
        :prev(pending){
        for(int j=0;j<count;++j){
            auto* c=constraints[j];
            if(!c->isEnabled() || dynamic_cast<btBackendPreparation*>(c))continue;
            keys.push_back(reinterpret_cast<uintptr_t>(c));
            keys.push_back(uintptr_t(c->getConstraintType()));
            keys.push_back(reinterpret_cast<uintptr_t>(&c->getRigidBodyA()));
            keys.push_back(reinterpret_cast<uintptr_t>(&c->getRigidBodyB()));
        }
        for(int j=0;j<nm;++j){
            auto* m=manifolds[j];
            if(!m->getNumContacts())continue;
            keys.push_back(0);
            keys.push_back(uintptr_t(m->getNumContacts()));
            keys.push_back(reinterpret_cast<uintptr_t>(m->getBody0()));
            keys.push_back(reinterpret_cast<uintptr_t>(m->getBody1()));
        }
        pending=&keys;
    }
    ~Neighbours(){pending=prev;}
};
// Scope the paired policy to a single solveGroup, not the whole world.
extern thread_local btTwo::Session* group;
struct Island {
    btTwo::Session* saved;
    Island(btTwo::Session* plan,btTypedConstraint** list,int count):saved(group){
        group=plan;
        if(plan && plan->native){
            group=nullptr;
            for(int i=0;i<count;++i)
                if(list[i]->isEnabled() && plan->owners.count(list[i])){group=plan;break;}
        }
        if(group)group->normalVelocity.clear();
    }
    ~Island(){group=saved;}
};
typedef std::vector<btPrepared1D*> Slots;
typedef btAlignedObjectArray<btSolverConstraint> Rows;
typedef btAlignedObjectArray<btSolverBody> Bodies;
Slots bindRows(btTwo::Session*,btHook::Run*,Rows&,const btContactSolverInfo&);
void conclude(Rows&,const Slots&);
void velocitySeeds(btTwo::Session*,Rows&,Bodies&,const Slots&,bool);
void replayNative(Rows&,Bodies&,const Slots&,bool);
}
