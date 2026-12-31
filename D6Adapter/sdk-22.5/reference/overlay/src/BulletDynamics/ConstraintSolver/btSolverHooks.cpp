#include "numeric.hpp"
#include "btBackendPreparation.h"
// New optional rigid-joint interface. Distributed under the Bullet zlib license.
#include "btSolverHooksInternal.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include <atomic>
#include <cmath>

namespace btHook {
thread_local Run* current=nullptr;
namespace {
std::atomic<uint64_t> nextToken{0};
thread_local Batch* live=nullptr;
thread_local uint64_t activeToken=0;
struct Access {
    Access(Batch* b) {
        if(live)fail("recursive solver callback");
        uint64_t id=nextToken.fetch_add(1,std::memory_order_relaxed)+1;
        if(!id)fail("solver callback token space exhausted");
        activeToken=id;live=b;
    }
    ~Access(){activeToken=0;live=nullptr;}
};
Batch* access(uint64_t token){return token && token==activeToken ? live : nullptr;}
Entry* entry(Batch* b,int i){
    return b && i>=0 && i<int(b->visible.size())?&b->rows[b->visible[i]]:nullptr;
}
bool admissible(btScalar& n,const btSolverRowSample& r,bool fp32){
    if(!std::isfinite(n) || !(n>=r.lower && n<=r.upper))return false;
    if(!fp32)return true;
    float seed;
    if(!d6n::input(n,seed) || seed<r.lower || seed>r.upper)return false;
    n=seed;
    return true;
}
}
void Batch::clear(){
    refresh=nullptr;rows.clear();visible.clear();rejected=false;
}
void Batch::reset(int backend,btScalar dt,bool fp32,bool interleaved){
    clear();
    event={BT_HOOK_PREPARED,backend,BT_HOOK_SINGLE,-1,current->substep,++current->group,dt,fp32,interleaved};
}
void Batch::add(const btTypedConstraint* owner,int source){
    if(!owner || source<0) fail("invalid prepared joint owner or ordinal");
    rows.emplace_back();
    rows.back().owner=owner;
    auto& r=rows.back().row;
    r.source=source;
    try {r.key=current->hooks->identify(*owner,source);}
    catch(...){ fail("identity callback failed"); }
    if(!r.key.owner && !r.key.row)return;
    if(!r.key.owner || !r.key.row ||
       current->owners.emplace(r.key.owner,owner).first->second!=owner ||
       current->names.emplace(owner,r.key.owner).first->second!=r.key.owner ||
       !current->keys.emplace(r.key.owner,r.key.row).second)
        fail("duplicate or invalid stable solver row identity");
    visible.push_back(int(rows.size())-1);
}
void Batch::emit(int kind){
    event.kind=kind;
    if(visible.empty())return;
    if(refresh)refresh();
    Access window(this);
    bool accepted=false;
    try {accepted=current->hooks->batch(event,btSolverBatch(activeToken));}
    catch(...){fail("solver batch callback threw");}
    if(!accepted || rejected)fail("solver batch or edit rejected");
}
void Batch::prepared(){
    emit(BT_HOOK_PREPARED);
    const btTypedConstraint* last=nullptr;
    btBackendPreparation* ext=nullptr;
    unsigned slot=0;
    for(auto& r:rows){
        if(last!=r.owner){
            last=r.owner;slot=0;
            ext=dynamic_cast<btBackendPreparation*>(const_cast<btTypedConstraint*>(last));
        }
        auto* p=ext?ext->prepared1D(r.row.source):nullptr;
        if(!p || !p->cache.supply)continue;
        auto& c=p->cache;c.slot=slot++;
        btScalar value=0;
        if(!c.supply(c.state,r.row.source,value))continue;
        if(r.seeded || r.custom || !std::isfinite(value) || value<p->lower || value>p->upper)
            fail("duplicate or invalid cached seed");
        r.seeded=true;r.seed=value;
    }
}
void Batch::before(int iteration,int phase){
    const bool transition=event.iteration<0 || event.phase!=phase;
    event.iteration=iteration;event.phase=phase;
    if(transition)emit(BT_HOOK_PHASE);
    emit(BT_HOOK_BEFORE);
}
void Batch::after(){emit(BT_HOOK_AFTER);}
void Batch::writeback(){emit(BT_HOOK_WRITEBACK);}
btScalar Batch::kernel(int i){
    if(i<0 || i>=int(rows.size()) || !rows[i].custom || event.kind!=BT_HOOK_BEFORE)
        fail("invalid kernel invocation");
    const auto& r=rows[i].row;
    btScalar next=r.impulse;
    bool accepted=false;
    try {accepted=current->hooks->solve(event,r,next);}
    catch(...){fail("solver kernel callback threw");}
    if(!accepted || !admissible(next,r,event.nativeFloat)) fail("invalid accumulated impulse");
    return next;
}
}
bool btSolverBatch::valid()const{return btHook::access(m_token)!=nullptr;}
int btSolverBatch::size()const{
    auto* b=btHook::access(m_token);
    return b?int(b->visible.size()):0;
}
bool btSolverBatch::read(int i,btSolverRowSample& out)const{
    auto* p=btHook::entry(btHook::access(m_token),i);
    if(!p)return false;
    out=p->row;return true;
}
bool btSolverBatch::seed(int i,btScalar value)const{
    auto* b=btHook::access(m_token);
    if(!b)return false;
    auto* p=btHook::entry(b,i);
    if(!p || b->event.kind!=BT_HOOK_PREPARED || p->seeded || p->row.impulse!=0 ||
       !btHook::admissible(value,p->row,b->event.nativeFloat)){
        b->rejected=true;return false;
    }
    p->seeded=true;
    p->seed=value;
    return true;
}
bool btSolverBatch::select(int i,bool custom)const{
    auto* b=btHook::access(m_token);
    if(!b)return false;
    auto* p=btHook::entry(b,i);
    if(!p || (b->event.kind!=BT_HOOK_PREPARED && b->event.kind!=BT_HOOK_PHASE)){
        b->rejected=true;return false;
    }
    p->custom=custom;return true;
}
int btRunWithSolverHooks(btPhysXTgsDynamicsWorld& w,btSolverHooks& hooks,int (*driver)(void*),void* data){
    if(!driver || btHook::current || w.getConstraintLifecycle().busy())return -1;
    btHook::Run run(&w,&hooks);
    struct Scope { ~Scope(){btHook::current=nullptr;} } scope;
    btHook::current=&run;
    int result=-1;
    try {result=driver(data);}
    catch(...){
        try {hooks.complete(false,-1);} catch(...) {}
        throw;
    }
    // A completion callback observes the committed status. It cannot veto
    // physics after writeback. Recursive entry remains disabled here.
    try {hooks.complete(result>=0,result);} catch(...) {}
    return result;
}
int btStepWithSolverHooks(btPhysXTgsDynamicsWorld& w,btSolverHooks& hooks,btScalar dt,int limit,btScalar fixed){
    struct Args {btPhysXTgsDynamicsWorld& world;btScalar dt;int limit;btScalar fixed;};
    Args args{w,dt,limit,fixed};
    return btRunWithSolverHooks(w,hooks,[](void* opaque){
        Args& a=*static_cast<Args*>(opaque);
        return a.world.stepSimulation(a.dt,a.limit,a.fixed);
    },&args);
}

unsigned btBackendPreparationVersion(){return 0x00020001u;}

unsigned btRowProgramVersion(){return 0x00020000u;}

bool btCacheHooksActive(const btPhysXTgsDynamicsWorld* w) {
    return btHook::current && btHook::current->world==w;
}
unsigned btCacheVersion(){return 0x00020000u;}

thread_local btTwo::Session* btTwo::current=nullptr;
unsigned btTwo::version(){return 0x00020000u;}
