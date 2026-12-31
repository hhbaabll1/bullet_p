#include "attempt.hpp"
#include <d6lr/host.h>
#include "effective.hpp"
#include "warm.hpp"
#include <d6z/host.h>
#include <d6n/host.h>
#include <d6a/host.hpp>
#include "tree_image.hpp"
#include <d6l/host.hpp>
#include "../../v1/src/state.hpp"
#include "../../v1/src/graph.hpp"
#include <algorithm>
namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
struct LifecycleAccess {
    static void constraintAt(World& w,int i,btTypedConstraint* q) noexcept {
        w.m_constraints[i]=q;
    }
    using State=Joint::State;
    static State& state(Joint& j){return *j.state_;}
    static void clock(World& w,btScalar& carry,btScalar& fixed,bool restore){
        if(restore){w.m_localTime=carry;w.m_fixedTimeStep=fixed;}
        else{carry=w.m_localTime;fixed=w.m_fixedTimeStep;}
    }
};
}
}

#include <d6f/host.h>
#include <d6g/host.h>
#include <d6i/host.h>
#include <d6m/host.h>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btFixedConstraint.h>
#include <typeinfo>
#include <d6t/host.h>
#include <BulletCollision/CollisionDispatch/btSimulationIslandManager.h>
#include <d6c/host.h>
#include <d6r/host.h>
#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>
#include <d6k/host.h>
#include <d6p/host.h>
#include "provider.hpp"
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <vector>
#include <d6b/host.h>
#include "orientation.h"
// Static, precision-specific bridge. The provider sees only V1 value types.
#include "internal.hpp"
#include <d6x/host.hpp>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <mutex>
#include <thread>

#include "rhs.hpp"
namespace d6x {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
namespace {
using H=D6XHandle;
struct Lease {
    H session=0;
    ~Lease() { if(session) impl::unpin(session); }
};
struct Owned {
    int sweeps=-1;
    D6PApiV2 projection{};
    Lease lease;  // Joint dies and drops its V1 session before this lease is returned.
    d6::Joint joint;
    H bodies[2]={};
    void remember(const D6XJointV2& p) {
        for(int k=0;k<2;++k) { bodies[k]=p.bodies[k]; }
    }
};
struct Context {
    D6LStatsV2 life{};
    bool whole=false,quarantined=false;
    bool stored=false;
    World& world;
    const std::thread::id owner=std::this_thread::get_id();
    bool inside=false;
    std::map<H,btRigidBody*> bodies;
    std::map<H,Owned> joints;
    explicit Context(World& w):world(w) {}
    void collect() noexcept {
        for(auto it=joints.begin();it!=joints.end();) {
            if(!it->second.joint.alive()) it=joints.erase(it); else ++it;
        }
    }
};

// Only publication and lookup use this lock. Do not hold it during callbacks.
// Context lifetime and all subsequent operations are confined to the owner thread.
struct Directory {
    std::mutex lock;
    std::map<H,Context> worlds;
    Context* find(H id) {
        std::lock_guard<std::mutex> guard(lock);
        auto i=worlds.find(id);
        if(i==worlds.end() || i->second.owner!=std::this_thread::get_id()) return nullptr;
        return &i->second;
    }
    void erase(H id) {
        std::lock_guard<std::mutex> guard(lock);
        worlds.erase(id);
    }
};
Directory& directory(){ static Directory registry; return registry; }
struct Scope {
    Context& c;
    explicit Scope(Context& x):c(x) { c.inside=true; }
    ~Scope(){ c.inside=false; }
};
template<class F> D6Status visit(H wid,F fn) noexcept {
    try {
        auto* c=directory().find(wid);
        if(!c) return D6X_STALE;
        if(c->inside || c->world.getConstraintLifecycle().busy()) return D6_BUSY;
        Scope held(*c);
        return fn(*c);
    } catch(...) { return D6_INTERNAL; }
}
template<class F> D6Status accessJoint(H wid,H jid,F fn) noexcept {
    return visit(wid,[&](Context& c)->D6Status {
        auto i=c.joints.find(jid);
        if(i==c.joints.end() || !i->second.joint.alive()) return D6X_STALE;
        return fn(c,i->second);
    });
}
template<class T> D6Status check(const T* p,uint32_t n) {
    if(!p) return D6_INVALID;
    if(n!=sizeof(T)) return D6_BUFFER_SIZE;
    if(p->version!=D6X_ABI_V2) return D6_ABI_MISMATCH;
    if(p->size!=sizeof(T)) return D6_BUFFER_SIZE;
    return p->reserved?D6_INVALID:D6_OK;
}
template<class T,class F> D6Status publish(T* out,uint32_t bytes,F write) noexcept {
    if(!out) return D6_INVALID;
    if(bytes!=sizeof(T)) return D6_BUFFER_SIZE;
    T value{};
    const D6Status rc=write(value);
    if(rc==D6_OK) *out=value;
    return rc;
}
bool validBackend(uint32_t b){return b==D6X_PGS || b==D6X_TGS;}
d6::Backend route(uint32_t b){return b==D6X_TGS?d6::Backend::TGS:d6::Backend::PGS;}
uint32_t backend(d6::Backend b){return b==d6::Backend::TGS?D6X_TGS:D6X_PGS;}
D6Status parameters(const D6XJointV2& in,d6::Parameters& p) {
    if(!in.id || !validBackend(in.backend)) return D6_INVALID;
    p.version=D6PREP_ABI_V1;
    p.desc=in.desc;
    for(unsigned k=0;k<2;++k) {
        if(in.frame_space[k]>D6X_FRAME_WORLD) return D6_INVALID;
        p.space[k]=d6::FrameSpace(in.frame_space[k]);
    }
    return D6_OK;
}
D6Status endpoints(Context& c,const D6XJointV2& p,d6::Endpoint (&ends)[2]) {
    if(p.bodies[0]==p.bodies[1]) return D6_INVALID;
    for(int k=0;k<2;++k) {
        if(p.bodies[k]) {
            auto it=c.bodies.find(p.bodies[k]);
            if(it==c.bodies.end()) return D6X_STALE;
            ends[k].body=it->second;
        }
        ends[k].actorInCom=p.actor_in_com[k];
    }
    return D6_OK;
}
// An application may opt into substep recovery. The provider ABI and
// its caches stay separate from the physical records in this image.
using Access=d6::LifecycleAccess;
using Wire=d6::detail::Wire;
using Bytes=btAlignedObjectArray<unsigned char>;
struct MotorState {
    d6::detail::SavedJoint joint;
    int sweeps=0;
    bool response64=false;
    unsigned jPolicy=0;
    bool cachePrecision=false;
    uint32_t signature() const {
        // 0x91..0x93 are outside legacy and D6E signatures. No layout change.
        if(jPolicy)return (cachePrecision?UINT32_C(0xa0000000):UINT32_C(0x90000000))|(jPolicy<<24)|(uint32_t(sweeps)+1u);
        return (uint32_t(sweeps)+1u) | (response64?UINT32_C(0xc0000000):0u);
    }
    // One physical substep can overwrite at most one physical sample.
    // Disk snapshots retain the entire chronological ring.
    size_t used=0,head=0;
    d6::ImpulseSample overwritten{};
    Access::State* owner=nullptr;
    bool source=false,paired=false,stored=false;
    uint32_t cacheFlags=0;
    D6Pose signedPose[2]{d6::identityPose(),d6::identityPose()};
    uint64_t substep=0;
    // Config and immutable endpoints must agree before any mutation.
    void layout(Wire& w){
        auto& j=joint;
        w.io(j.id);w.io(j.slot);w.io(j.p);d6::detail::backendIO(w,j.route);
        for(int i=0;i<2;++i){w.io(j.actor[i]);w.io(j.offset[i]);}
        uint32_t budget=signature();
        w.io(budget);w.io(source);w.io(stored);w.io(cacheFlags);
    }
    void io(Wire& w,size_t& budget){
        joint.io(w,budget);
        w.io(substep);w.io(paired);
        if(paired){
            if(!source || !joint.p.desc.extended_limits)w.fail();
            for(auto& p:signedPose){w.io(p);if(!d6::detail::valid(p))w.fail();}
        }
        if(!joint.typed || substep==UINT64_MAX)w.fail();
    }
};
struct PeerState {
    btTypedConstraint* identity=nullptr;
    uint32_t kind=0,route=0;
    uint64_t endpoints[2]{};
    bool enabled=false,suppressed=false,broken=false,feedback=false;
    btScalar impulse=0,ratio=0;
    btJointFeedback reaction{};
    btPhysXTgsFeedback wrench;
    Bytes phase;
    bool coupled=false;
    void io(Wire& w){
        w.io(enabled);w.io(suppressed);w.io(broken);w.io(impulse);
        for(auto* v:{&wrench.m_forceA,&wrench.m_forceB,&wrench.m_torqueA,&wrench.m_torqueB,
                     &wrench.m_linearImpulse,&wrench.m_angularImpulse})w.io(*v);
        w.io(wrench.m_broken);
        if(feedback){
            w.io(reaction.m_appliedForceBodyA);w.io(reaction.m_appliedForceBodyB);
            w.io(reaction.m_appliedTorqueBodyA);w.io(reaction.m_appliedTorqueBodyB);
        }
        if(coupled){
            Bytes active;active.copyFromArray(phase);
            w.blob(phase);
            // BTPXCP01 encodes category, both stable IDs and reference signs.
            if(active.size()<36 || phase.size()!=active.size() ||
               std::memcmp(&active[0],&phase[0],35)!=0 || phase[35]>3 ||
               bool(phase[35]&2)!=broken)w.fail();
        }
    }
    void layout(Wire& w) {
        w.io(kind);w.io(route);w.io(endpoints[0]);w.io(endpoints[1]);
        w.io(feedback);w.io(coupled);w.io(ratio);
    }
};
bool hasRef(btRigidBody& b,btTypedConstraint* q){
    for(int j=0;j<b.getNumConstraintRefs();++j)if(b.getConstraintRef(j)==q)return true;
    return false;
}
struct Image {
    btScalar carry=0,fixed=0;
    std::vector<btRigidBody*> bodies;
    std::vector<btTransform> graphics;
    std::vector<d6::detail::ActorState> actors;
    std::vector<PeerState> peers;
    std::vector<MotorState> motors;
    static uint64_t index(const btRigidBody& b){
        return &b==&btTypedConstraint::getFixedBody()?0:uint64_t(b.getWorldArrayIndex()+1);
    }
    bool oneStep=false;
    D6Status capture(Context& c,bool stepOnly=false){
        oneStep=stepOnly;
        World& w=c.world;
        Access::clock(w,carry,fixed,false);
        const int n=w.getNumCollisionObjects();
        if(!n || n>65536 || c.joints.empty() || c.joints.size()>65536)return D6_UNSUPPORTED;
        actors.resize(n);bodies.resize(n);graphics.resize(n,btTransform::getIdentity());
        for(int i=0;i<n;++i){
            auto* b=btRigidBody::upcast(w.getCollisionObjectArray()[i]);
            actors[i].id=i+1;bodies[i]=b;actors[i].motionDriven=true;
            if(b && b->getMotionState())b->getMotionState()->getWorldTransform(graphics[i]);
            if(!b || index(*b)!=uint64_t(i+1) || !actors[i].capture(w,*b))return D6_UNSUPPORTED;
        }
        peers.resize(w.getNumConstraints());
        std::map<btTypedConstraint*,unsigned> slots;
        for(int i=0;i<w.getNumConstraints();++i){
            auto* q=w.getConstraint(i);
            auto& p=peers[i];p.identity=q;slots.emplace(q,i);
            p.kind=uint32_t(q->getConstraintType());p.route=uint32_t(w.getConstraintBackend(q));
            p.endpoints[0]=index(q->getRigidBodyA());p.endpoints[1]=index(q->getRigidBodyB());
            p.enabled=q->isEnabled();p.broken=q->isPhysXBroken();
            p.suppressed=hasRef(q->getRigidBodyA(),q);
            p.impulse=q->internalGetAppliedImpulse();p.wrench=q->getPhysXTgsFeedback();
            if(auto* f=q->getJointFeedback()){p.feedback=true;p.reaction=*f;}
            if(auto* link=dynamic_cast<btPhysXCouplingConstraint*>(q)){
                p.ratio=link->getRatio();
                if(link->getReference(0) || link->getReference(1)){
                    if(!link->saveCouplingPhase(p.phase).isOk())return D6_UNSUPPORTED;
                    p.coupled=true;
                }
            }
        }
        motors.reserve(c.joints.size());
        size_t budget=262144;
        for(auto& e:c.joints){
            if(!e.second.joint.alive())return D6X_STALE;
            auto& s=Access::state(e.second.joint);
            if(!s.typed || !slots.count(s.owner()) || !s.attached())return D6_UNSUPPORTED;
            if(!oneStep){
                if(s.limit>budget)return D6_CAPACITY;
                budget-=s.limit;
            }
            motors.emplace_back();auto& m=motors.back();auto& j=m.joint;
            j.id=s.diag.id;j.slot=slots.at(s.owner());j.typed=true;j.route=s.backend();j.p=s.config;
            j.enabled=s.owner()->isEnabled();j.broken=s.owner()->isBroken();
            j.force=s.owner()->getCommonParameters().m_breakForce;
            j.torque=s.owner()->getCommonParameters().m_breakTorque;
            j.hasCover=s.hasCover;if(j.hasCover)j.cover=s.cover;
            j.revision=s.diag.revision;j.completed=s.diag.completed;j.calls=s.diag.prepareCalls;
            j.capacity=s.limit;m.owner=&s;
            if(oneStep){
                m.used=s.samples.size();m.head=s.head;
                if(m.used && m.used==s.limit)m.overwritten=s.samples[s.head];
            }else s.ordered(j.history);
            m.source=s.sourceSetter;m.sweeps=s.sweeps;m.response64=s.response64;m.jPolicy=s.jPolicy;m.stored=s.rowStored;m.paired=s.pairValid;
            if(s.common){m.cachePrecision=bool(s.common->ordered);m.cacheFlags=s.common->options.flags;m.substep=s.common->substep;}
            for(int i=0;i<2;++i){
                j.actor[i]=s.ends[i].body?index(*s.ends[i].body):0;
                j.offset[i]=s.ends[i].actorInCom;
                if(m.paired)m.signedPose[i].q=s.pair[i];
            }
        }
        std::sort(motors.begin(),motors.end(),[](const MotorState& a,const MotorState& b){
            return a.joint.slot<b.joint.slot;
        });
        return D6_OK;
    }
    // The envelope uses the existing bounded CRC wire codec. It carries
    // an independent payload tag and never stores handles or pointers.
    bool io(Wire& w,bool load){
        uint32_t magic=D6L_EXT_HOST,version=D6L_ABI_V2,nb=actors.size(),nc=peers.size(),nj=motors.size();
        w.io(magic);w.io(version);w.io(nb);w.io(nc);w.io(nj);
        if(!w.good() || magic!=D6L_EXT_HOST || version!=D6L_ABI_V2 ||
           nb!=actors.size() || nc!=peers.size() || nj!=motors.size())return false;
        w.io(carry);w.io(fixed);
        if(carry<0 || fixed<0 || (fixed>0 && carry>fixed))return false;
        for(size_t i=0;i<actors.size();++i){
            actors[i].io(w);
            bool present=bodies[i]->getMotionState()!=nullptr;w.io(present);
            if(present!=(bodies[i]->getMotionState()!=nullptr))return false;
            if(present)d6::detail::frameIO(w,graphics[i]);
            if(!w.good() || actors[i].id!=i+1)return false;
        }
        size_t budget=262144;
        for(auto& m:motors){
            Wire expected;m.layout(expected);
            uint32_t sweeps=m.signature();
            w.io(sweeps);w.io(m.source);w.io(m.stored);w.io(m.cacheFlags);
            if(sweeps!=m.signature())return false;
            m.io(w,budget);
            Wire got;m.layout(got);
            if(!w.good() || !got.good() || !expected.good() || got.encoded()!=expected.encoded())return false;
        }
        for(auto& p:peers){
            Wire expected;p.layout(expected);
            p.layout(w);
            Wire got;p.layout(got);
            if(!w.good() || !got.good() || !expected.good() || got.encoded()!=expected.encoded())return false;
            p.io(w);if(!w.good())return false;
        }
        for(auto& m:motors){
            const auto& p=peers[m.joint.slot];
            if(p.enabled!=m.joint.enabled || p.broken!=m.joint.broken)return false;
        }
        return !load || w.done();
    }
    bool matches(Context& c){
        auto& world=c.world;
        if(c.joints.size()!=motors.size() || int(actors.size())!=world.getNumCollisionObjects() ||
           int(peers.size())!=world.getNumConstraints())return false;
        for(int i=0;i<world.getNumCollisionObjects();++i)
            if(world.getCollisionObjectArray()[i]!=bodies[i] || !actors[i].matches(world,*bodies[i]))return false;
        for(int i=0;i<world.getNumConstraints();++i){
            auto* q=world.getConstraint(i);
            if(peers[i].identity!=q || bool(q->getJointFeedback())!=peers[i].feedback)return false;
        }
        return true;
    }
    bool apply(Context& c){
        auto& w=c.world;
        if(!matches(c))return false;
        // Finish every potentially allocating operation before overwriting
        // joint histories. A disk import has its own independent undo image.
        if(!oneStep)for(auto& m:motors)m.joint.history.reserve(m.joint.capacity);
        for(auto& p:peers)if(p.coupled){
            auto* q=static_cast<btPhysXCouplingConstraint*>(p.identity);
            if(!q->restoreCouplingPhase(p.phase).isOk() || q->getRatio()!=p.ratio)return false;
        }
        for(auto& m:motors){
            auto& s=*m.owner;auto& j=m.joint;
            if(s.diag.id!=j.id || s.owner()!=peers[j.slot].identity)return false;
            auto params=s.owner()->getCommonParameters();
            if(params.m_breakForce!=j.force || params.m_breakTorque!=j.torque){
                params.m_breakForce=j.force;params.m_breakTorque=j.torque;
                if(!s.owner()->setCommonParameters(params).isOk())return false;
            }
            s.invalidate();s.retirePhase();s.framesValid=s.rawValid=s.latched=s.masked=false;
            s.diag.revision=j.revision;s.diag.completed=j.completed;s.diag.prepareCalls=j.calls;
            s.diag.hasLastBatch=false;s.diag.lastStatus=D6_OK;
            s.hasCover=j.hasCover;s.cover=j.cover;s.pairValid=m.paired;
            for(int i=0;i<2;++i)s.pair[i]=m.signedPose[i].q;
            if(oneStep){
                s.samples.resize(m.used);s.head=m.head;
                if(m.used && m.used==j.capacity)s.samples[m.head]=m.overwritten;
            }else{
                s.samples.swap(j.history);s.head=0;s.limit=j.capacity;
            }
            if(s.common){
                s.common->substep=m.substep;s.common->tgsLayout.reset();s.common->nativePeers.clear();
                s.common->reason=D6_REUSE_NO_HISTORY;
            }
            s.repairRefs=j.broken && !peers[j.slot].suppressed;
        }
        for(auto& p:peers){
            auto* q=p.identity;
            if(auto* joint=dynamic_cast<btPhysXOrdinaryRigidJoint*>(q)){
                if(joint->isBroken() && !p.broken)joint->repair();
                if(p.broken && !joint->isBroken()){
                    btPhysXTgsFeedback broken;broken.m_broken=true;
                    joint->onPhysXTgsFeedback(broken);
                }
            }
            q->onPhysXTgsFeedback(p.wrench);q->internalSetAppliedImpulse(p.impulse);
            if(p.feedback)*q->getJointFeedback()=p.reaction;
            q->setEnabled(p.enabled);
            if(p.suppressed!=hasRef(q->getRigidBodyA(),q))
                for(auto* b:{&q->getRigidBodyA(),&q->getRigidBodyB()}){
                    if(p.suppressed)b->addConstraintRef(q);else b->removeConstraintRef(q);
                }
        }
        // Coupling restore and repair can wake endpoints. Restore the
        // scene clock and actors last, including sleep, interpolation and loads.
        Access::clock(w,carry,fixed,true);
        auto& route=w.getContactRouting();
        if(route.isSceneContactGenerationEnabled())
            for(auto* b:bodies)if(!route.resetSceneContactCache(*b).isOk())return false;
        // Never warm start from a rejected contact, even if Bullet keeps
        // a persistent pair for the next call. Keep application point data.
        auto* dispatcher=w.getDispatcher();
        for(int i=0;i<dispatcher->getNumManifolds();++i){
            auto* m=dispatcher->getManifoldByIndexInternal(i);
            route.invalidatePairPatches(*m->getBody0(),*m->getBody1());
            for(int k=0;k<m->getNumContacts();++k){
                auto& pt=m->getContactPoint(k);
                pt.m_appliedImpulse=pt.m_appliedImpulseLateral1=pt.m_appliedImpulseLateral2=0;
            }
        }
        for(size_t i=0;i<actors.size();++i){
            if(!actors[i].apply(w,*bodies[i]))return false;
            bodies[i]->setCompanionId(-1);
            if(auto* target=bodies[i]->getMotionState())target->setWorldTransform(graphics[i]);
        }
        return true;
    }
    bool resume(Context& c) noexcept {
        try{return apply(c);}catch(...){return false;}
    }
};

D6Status storeState(H w,const char* path,bool load){
    if(!path || !*path)return D6_INVALID;
    return visit(w,[&](Context& c)->D6Status {
        Wire wire;
        if(load && !wire.load(path))return D6_INVALID;
        Image candidate;
        if(auto rc=candidate.capture(c))return rc;
        if(!candidate.io(wire,load))return D6_INVALID;
        if(!load)return wire.save(path)?D6_OK:D6_OPEN_FAILED;
        if(!candidate.matches(c))return D6_INVALID;
        Image undo;
        if(auto rc=undo.capture(c))return rc;
        if(candidate.resume(c))return D6_OK;
        if(!undo.resume(c)){++c.life.failed;return D6_INTERNAL;}
        return D6_INVALID;
    });
}
D6Status failure(Context& c){
    if(auto rc=c.world.lastStatus())return rc;
    return d6::D6_HOST_REJECTED;
}
D6Status runOne(Context& c,btScalar dt){
    if(c.life.active && !btCacheHooksActive(&c.world)){
        struct Idle final:btSolverHooks {
            btSolverRowKey identify(const btTypedConstraint&,int)override{return {};}
            bool batch(const btSolverEvent&,const btSolverBatch&)override{return true;}
        } hook;
        return btStepWithSolverHooks(c.world,hook,dt,1,dt)==1?D6_OK:failure(c);
    }
    return c.world.stepSimulation(dt,1,dt)==1?D6_OK:failure(c);
}
// A source-slot to current-slot bijection, not an inference from poses or names.
// Actor ids in D6L start at 1 (0 denotes the fixed world); slots start at 0.
struct Reorder {
    std::vector<uint32_t> body,peer,invBody,invPeer;
    static bool permutation(const uint32_t* p,size_t n,std::vector<uint32_t>& f,std::vector<uint32_t>& inv){
        if(!p || !n)return false;
        inv.assign(n,UINT32_MAX);f.assign(p,p+n);
        for(uint32_t i=0;i<n;++i){
            if(f[i]>=n || inv[f[i]]!=UINT32_MAX)return false;
            inv[f[i]]=i;
        }
        return true;
    }
    template<class T>static void order(std::vector<T>& v,const std::vector<uint32_t>& from){
        std::vector<T> copy;
        copy.reserve(v.size());
        for(auto src:from)copy.emplace_back(std::move(v[src]));
        v.swap(copy);
    }
    void remap(Image& img,bool toArchive) const {
        const auto& from=toArchive?body:invBody;
        const auto& slots=toArchive?invPeer:peer;
        const auto& labels=toArchive?invBody:body;
        auto reindex=[&](uint64_t& id){if(id)id=uint64_t(labels.at(id-1))+1;};
        order(img.bodies,from);order(img.graphics,from);order(img.actors,from);
        order(img.peers,toArchive?peer:invPeer);
        for(size_t i=0;i<img.actors.size();++i)img.actors[i].id=i+1;
        for(auto& p:img.peers)for(auto& e:p.endpoints)reindex(e);
        for(auto& m:img.motors){
            m.joint.slot=slots.at(m.joint.slot);
            for(auto& e:m.joint.actor)reindex(e);
        }
        std::sort(img.motors.begin(),img.motors.end(),[](const MotorState& a,const MotorState& b){
            return a.joint.slot<b.joint.slot;
        });
    }
};
D6Status restoreMapped(H w,const char* path,const uint32_t* b,uint32_t nb,const uint32_t* p,uint32_t np){
    if(!path || !*path || !b || !p)return D6_INVALID;
    return visit(w,[&](Context& c)->D6Status{
        if(c.quarantined)return D6_INTERNAL;
        if(nb!=uint32_t(c.world.getNumCollisionObjects()) || np!=uint32_t(c.world.getNumConstraints()))return D6_INVALID;
        Reorder map;
        if(!Reorder::permutation(b,nb,map.body,map.invBody) || !Reorder::permutation(p,np,map.peer,map.invPeer))return D6_INVALID;
        Wire wire;
        if(!wire.load(path))return D6_INVALID;
        Image candidate;
        if(auto rc=candidate.capture(c))return rc;
        map.remap(candidate,true);
        if(!candidate.io(wire,true))return D6_INVALID;
        map.remap(candidate,false);
        if(!candidate.matches(c))return D6_INVALID;
        Image undo;
        if(auto rc=undo.capture(c))return rc;
        if(candidate.resume(c)){
            // Finite SI scans are order dependent. Publish the archived
            // constraint order only after complete restoration. The object
            // array, allocation, endpoint bindings and stable handles stay put.
            for(uint32_t i=0;i<np;++i)
                Access::constraintAt(c.world,int(i),candidate.peers[map.peer[i]].identity);
            return D6_OK;
        }
        if(!undo.resume(c)){++c.life.failed;c.quarantined=true;return D6_INTERNAL;}
        return D6_INVALID;
    });
}
// The guard spans the complete public drive() including observation and
// phase-specific admission. A non-entered request cannot evict a warm cache.
template<class F>D6Status recover(Context& c,bool full,F run){
    if(d6lr::current)return D6_BUSY;
    Image image;
    if(auto rc=image.capture(c,!full))return rc;
    d6lr::Attempt attempt(&c.world,&c.world.getContactRouting());
    struct Guard {
        const btPhysXTgsDynamicsWorld* parent=btTwo::protectedWorld;
        Guard(d6lr::Attempt& a){btTwo::protectedWorld=a.world;d6lr::current=&a;}
        ~Guard(){d6lr::current=nullptr;btTwo::protectedWorld=parent;}
    } guard(attempt);
    D6Status rc=D6_INTERNAL;
    try{rc=run();}catch(...){rc=D6_INTERNAL;}
    if(rc==D6_OK){c.life.committed+=attempt.count;return D6_OK;}
    if(!attempt.entered)return rc;
    bool ok=false;
    try{
        // Never replay into a topology which the application replaced.
        if(image.matches(c)){
            if(attempt.scene)attempt.scene();
            if(attempt.actors)attempt.actors();
            ok=image.resume(c);
        }
    }catch(...){ok=false;}
    if(!ok){++c.life.failed;c.quarantined=true;return D6_INTERNAL;}
    c.life.rolled_back+=attempt.count;
    return rc;
}
template<class F>D6Status protectedStep(Context& c,F run){
    if(!c.life.active)return run();
    auto execute=[&]()->D6Status {
        auto* a=d6lr::current;
        if(!a || a->world!=&c.world)return D6_INTERNAL;
        ++a->count;
        return run();
    };
    if(c.whole)return execute();
    return recover(c,false,execute);
}

D6Status createImpl(H session,H wid,const D6XJointV2* desc,uint32_t bytes,H* out,bool source,int sweeps=-1,bool response64=false,unsigned rowPolicy=0) {
    if(!out) return D6_INVALID;
    if(auto rc=check(desc,bytes)) return rc;
    return visit(wid,[&](Context& c)->D6Status {
        d6::Parameters p;
        d6::Endpoint ends[2];
        if(auto rc=parameters(*desc,p)) return rc;
        if(auto rc=endpoints(c,*desc,ends)) return rc;
        const H id=impl::token();
        auto result=c.joints.try_emplace(id);
        if(!result.second) return D6_INTERNAL;
        auto& entry=result.first->second;
        // Reserve registry space before mutating the world. Erase rejected entries
        // even on an exception. The temporary session goes away before release.
        struct Pending {
            Context& context;
            H id;
            ~Pending(){ if(id) context.joints.erase(id); }
        } pending{c,id};
        d6::Session s;
        if(auto rc=impl::pin(session,s)) return rc;
        entry.lease.session=session;
        entry.projection=d6::ProviderAccess::projection(s);
        entry.sweeps=sweeps;
        if(response64 && !s.policy())return D6_UNSUPPORTED;
        if(sweeps>=0){
            if(!entry.projection.project || btBackendPreparationVersion()!=0x00020001u)return D6_UNSUPPORTED;
            if(auto rc=entry.joint.createPrepared(s,c.world,desc->id,ends[0],ends[1],p,route(desc->backend),sweeps))return rc;
        }else if(auto rc=entry.joint.createReferenced(s,c.world,desc->id,ends[0],ends[1],p,route(desc->backend))) return rc;
        Access::state(entry.joint).response64=response64;
        Access::state(entry.joint).jPolicy=rowPolicy;
        if(source)entry.joint.enableSourceMode();
        if(sweeps>=0)if(auto rc=entry.joint.rowPolicy(c.stored))return rc;
        entry.remember(*desc);
        pending.id=0;
        *out=id;
        return D6_OK;
    });
}
D6Status create(H session,H wid,const D6XJointV2* desc,uint32_t bytes,H* out) {
    return createImpl(session,wid,desc,bytes,out,false);
}
// Additional value-only table. Uses the original owner-thread checks and
// staged publication. No lifetime-sensitive Bullet pointers leave the host.
D6Status sampleBuild(H w,H j,uint32_t kind,D6BSampleV2* out,uint32_t n) {
    return publish(out,n,[&](D6BSampleV2& x){
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status {
            d6::JointInfo i;
            if(auto rc=e.joint.info(i))return rc;
            x.version=D6X_ABI_V2;x.size=sizeof(x);x.id=i.id;x.revision=i.revision;
            if(kind==D6X_PREVIEW)return e.joint.preview(x.input,x.batch);
            if(kind==D6X_LAST_BATCH)return e.joint.lastPrepared(x.input,x.batch);
            return D6_INVALID;
        });
    });
}
D6Status createSource(H s,H w,const D6XJointV2* d,uint32_t n,H* out){
    if(!out)return D6_INVALID;
    if(auto rc=check(d,n))return rc;
    auto v=*d;
    if(!d6b::setter(v.desc))return D6_INVALID;
    return createImpl(s,w,&v,n,out,true);
}
D6Status setPair(H w,H j,const D6BPairV2* in,uint32_t n) {
    if(!in)return D6_INVALID;
    if(n!=sizeof(*in)||in->size!=sizeof(*in))return D6_BUFFER_SIZE;
    if(in->version!=D6X_ABI_V2)return D6_ABI_MISMATCH;
    return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.setSourcePair(in->body);});
}
D6Status getPair(H w,H j,D6BPairV2* out,uint32_t n) {
    return publish(out,n,[&](D6BPairV2& x){
        return accessJoint(w,j,[&](Context&,Owned& e){
            x.version=D6X_ABI_V2;x.size=sizeof(x);
            return e.joint.sourcePair(x.body);
        });
    });
}
D6Status relativeSeed(H w,H j,const D6Quat* q,uint32_t n){
    if(!q)return D6_INVALID;
    if(n!=sizeof(*q))return D6_BUFFER_SIZE;
    return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
        if(e.joint.sourceMode())return D6_UNSUPPORTED;
        return e.joint.resetContinuity(q);
    });
}

D6Status destroy(H w,H j) {
    return accessJoint(w,j,[&](Context& c,Owned& e)->D6Status {
        if(auto rc=e.joint.destroy()) return rc;
        c.joints.erase(j);
        return D6_OK;
    });
}
D6Status get(H w,H j,D6XJointV2* out,uint32_t n) {
    return publish(out,n,[&](D6XJointV2& d) {
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status {
            d6::Parameters p;
            d6::JointInfo info;
            if(auto rc=e.joint.parameters(p)) return rc;
            if(auto rc=e.joint.info(info)) return rc;
            d.version=D6X_ABI_V2; d.size=sizeof(d); d.id=info.id;
            d.desc=p.desc; d.backend=backend(info.backend);
            for(int k=0;k<2;++k) {
                d.frame_space[k]=uint32_t(p.space[k]); d.bodies[k]=e.bodies[k]; 
                if(auto rc=e.joint.actorFrame(k,d.actor_in_com[k]))return rc;
            }
            return D6_OK;
        });
    });
}
D6Status edit(H w,H j,const D6XJointV2* d,uint32_t n,bool rebind) {
    if(auto rc=check(d,n)) return rc;
    return accessJoint(w,j,[&](Context& c,Owned& e)->D6Status {
        d6::Parameters p;
        d6::JointInfo info;
        if(auto rc=parameters(*d,p)) return rc;
        if(auto rc=e.joint.info(info)) return rc;
        if(info.id!=d->id) return D6_INVALID;
        if(!rebind) {
            if(std::memcmp(e.bodies,d->bodies,sizeof(e.bodies)))return D6_INVALID;
            for(int k=0;k<2;++k) {
                D6Pose current;
                if(auto rc=e.joint.actorFrame(k,current))return rc;
                if(std::memcmp(&current,&d->actor_in_com[k],sizeof(current)))return D6_INVALID;
            }
            if(e.joint.sourceMode() && !d6b::setter(p.desc))return D6_INVALID;
            return e.joint.update(p,route(d->backend));
        }
        d6::Endpoint ends[2];
        if(auto rc=endpoints(c,*d,ends)) return rc;
        d6::Parameters old;
        if(auto rc=e.joint.parameters(old)) return rc;
        if(info.backend!=route(d->backend) || old.space[0]!=p.space[0] || old.space[1]!=p.space[1] ||
           std::memcmp(&old.desc,&p.desc,sizeof(p.desc))) return D6_INVALID;
        if(auto rc=e.joint.rebind(ends[0],ends[1])) return rc;
        e.remember(*d);
        return D6_OK;
    });
}
D6Status update(H w,H j,const D6XJointV2* d,uint32_t n){return edit(w,j,d,n,false);}
D6Status rebind(H w,H j,const D6XJointV2* d,uint32_t n){return edit(w,j,d,n,true);}
D6Status reroute(H w,H j,uint32_t b) {
    if(!validBackend(b)) return D6_INVALID;
    return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.setBackend(route(b));});
}
D6Status control(H w,H j,uint32_t op) {
    return accessJoint(w,j,[&](Context&,Owned& e)->D6Status {
        if(op==D6X_ENABLE && e.joint.coordinate() && e.joint.coordinate()->isPhysXBroken())return D6_BUSY;
        switch(op) {
            case D6X_DISABLE:case D6X_ENABLE: return e.joint.setEnabled(op==D6X_ENABLE);
            case D6X_REPAIR:return e.joint.repair();
            case D6X_SLEEP:return e.joint.sleep();
            case D6X_WAKE:return e.joint.wake();
            case D6X_CLEAR_CONTINUITY:return e.joint.resetContinuity();
            default:return D6_INVALID;
        }
    });
}
D6Status thresholds(H w,H j,double f,double t) {
    btScalar force,torque;
    if(!d6n::environment())return D6_UNSUPPORTED;
    if(f<0 || t<0 || !d6n::input(f,force) || !d6n::input(t,torque))return D6X_RANGE;
    return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.setBreakForce(force,torque);});
}
template<class F> D6Status drive(H w,const D6XStepV2* p,uint32_t n,F fn) {
    if(auto rc=check(p,n)) return rc;
    const auto request=*p;
    btScalar dt; float sourceTime;
    if(!request.substeps || request.substeps>D6X_MAX_SUBSTEPS ||
       !d6n::step(request.dt,dt,sourceTime))return D6X_RANGE;
    return visit(w,[&](Context& c)->D6Status {
        if(c.quarantined)return D6_INTERNAL;
        if(c.whole)return recover(c,true,[&]{return fn(c,request,dt);});
        return fn(c,request,dt);
    });
}
D6Status step(H w,const D6XStepV2* p,uint32_t n) {
    return drive(w,p,n,[](Context& c,const D6XStepV2& request,btScalar dt)->D6Status {
        for(uint32_t i=0;i<request.substeps;++i) {
            if(auto rc=protectedStep(c,[&]{return runOne(c,dt);}))return rc;
        }
        return D6_OK;
    });
}
D6Status info(H w,H j,D6XJointInfoV2* out,uint32_t n) {
    return publish(out,n,[&](D6XJointInfoV2& d){
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status {
            d6::JointInfo i;
            if(auto rc=e.joint.info(i)) return rc;
            d.version=D6X_ABI_V2; d.size=sizeof(d);
            d.id=i.id; d.revision=i.revision; d.completed=i.completed; d.prepare_calls=i.prepareCalls;
            d.backend=backend(i.backend); d.enabled=i.enabled; d.broken=i.broken; d.sleeping=i.sleeping;
            d.feedback_valid=i.feedbackValid; d.batch_valid=i.hasLastBatch;
            d.host_flags=i.hostFlags; d.last_status=i.lastStatus;
            d.break_force=i.breakForce; d.break_torque=i.breakTorque;
            if(i.feedbackValid) for(int k=0;k<3;++k) {
                d.force[0][k]=i.forceA[k]; d.force[1][k]=i.forceB[k];
                d.torque[0][k]=i.torqueA[k]; d.torque[1][k]=i.torqueB[k];
                d.host_linear_impulse[k]=i.hostLinearImpulse[k];
                d.host_angular_impulse[k]=i.hostAngularImpulse[k];
            }
            d6::CacheInfo ci;
            const auto rc=e.joint.cacheInfo(ci);
            if(rc==D6_OK) {
                d.cache_info_valid=1; d.admission=ci.admission; d.captured=ci.captured;
                d.seeded=ci.seeded; d.max_seed=ci.maxSeed;
            } else if(rc!=D6_UNSUPPORTED) return rc;
            return D6_OK;
        });
    });
}
#include "binding.inc"
#include "effective.inc"
#include "dispatch.inc"
D6Status frame(H w,H j,uint32_t endpoint,uint32_t space,D6Pose* out,uint32_t n) {
    if(endpoint>1 || space>D6X_FRAME_WORLD) return D6_INVALID;
    return publish(out,n,[&](D6Pose& p){
        return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.frame(endpoint,d6::FrameSpace(space),p);});
    });
}
D6Status rows(H w,H j,uint32_t sample,D6BatchV1* out,uint32_t n,uint32_t cap) {
    if(sample!=D6X_PREVIEW && sample!=D6X_LAST_BATCH) return D6_INVALID;
    if(cap>D6PREP_MAX_ROWS) return D6_CAPACITY;
    return publish(out,n,[&](D6BatchV1& batch){
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status {
            D6InputV1 input{};
            const auto rc=sample==D6X_PREVIEW?e.joint.preview(input,batch):e.joint.lastPrepared(input,batch);
            if(rc) return rc;
            if(batch.count>cap) return D6_CAPACITY;
            return D6_OK;
        });
    });
}
D6Status plan(H w,H j,D6PolicyPlanV1* out,uint32_t n) {
    return publish(out,n,[&](D6PolicyPlanV1& p){
        return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.lastPlan(p);});
    });
}
D6Status impulses(H w,H j,uint32_t sample,D6CacheV1* out,uint32_t n) {
    if(sample!=D6X_READ_SNAPSHOT && sample!=D6X_READ_REUSABLE) return D6_INVALID;
    return publish(out,n,[&](D6CacheV1& p){
        return accessJoint(w,j,[&](Context&,Owned& e) {
            if(sample==D6X_READ_SNAPSHOT) return e.joint.lastImpulseSnapshot(p);
            return e.joint.lastImpulseCache(p);
        });
    });
}
// Compiled inside the pinned V2 binding's private namespace. Only host values
// cross this boundary. No callback calls an external solver or edits any row.
D6Status createPrepared(H session,H w,const D6XJointV2* d,uint32_t n,uint32_t sweeps,H* out) {
    if(!out)return D6_INVALID;
    if(auto rc=check(d,n))return rc;
    if(sweeps>uint32_t(std::numeric_limits<int>::max()))return D6X_RANGE;
    auto v=*d;
    if(!d6b::setter(v.desc))return D6_INVALID;
    return createImpl(session,w,&v,n,out,true,int(sweeps));
}

D6Status publishDetails(D6KTraceV2& t,Owned& e,const D6PTraceV2& map) {
    auto* ext=dynamic_cast<btBackendPreparation*>(e.joint.coordinate());
    if(!ext)return D6_UNSUPPORTED;
    t.map=map;
    for(unsigned i=0;i<map.plan.active.count;++i) {
        const auto* p=ext->prepared1D(int(i));
        if(!p || !p->ready)return D6X_NO_SAMPLE;
        auto& a=t.rows[i];
        a.slot=map.result.active_to_backend[i];
        a.ready=p->ready;a.position_count=p->positionCount;a.velocity_count=p->velocityCount;
        a.dt=p->dt;a.h=p->h;a.response=p->response;
        a.initial_speed=p->initialSpeed;a.kinematic_speed=p->kinematicSpeed;
        a.target_velocity=p->targetVelocity;a.initial_bias=p->initialBias;
        a.bias_scale=p->biasScale;a.max_bias=p->maxBias;a.velocity_multiplier=p->velocityMultiplier;
        a.lower=p->lower;a.upper=p->upper;a.inverse_diagonal=p->inverseDiagonal;
        a.cfm=p->cfm;a.position_rhs=p->positionRhs;a.velocity_rhs=p->velocityRhs;
        a.last_position_rhs=p->lastPositionRhs;a.last_velocity_rhs=p->lastVelocityRhs;
        a.position_impulse=p->positionImpulse;a.velocity_impulse=p->velocityImpulse;
        for(int side=0;side<2;++side)for(int k=0;k<3;++k) {
            a.arm[side][k]=p->arm[side][k];a.correction[side][k]=p->correction[side][k];
            a.locked[side][k]=p->locked[side][k];a.spin[side][k]=p->spin[side][k];
        }
    }
    return D6_OK;
}

struct Traced {
    Owned* entry;
    uint64_t id;
    uint32_t route;
    uint64_t completed;
    unsigned cursor=0;
};
struct TraceObserver final:btSolverHooks {
    std::vector<Traced> slots;
    std::map<const btTypedConstraint*,size_t> owners;
    std::map<uint64_t,size_t> ids;
    D6KTraceV2* extra=nullptr;
    D6PTraceV2* trace=nullptr;
    btSolverRowKey identify(const btTypedConstraint& c,int source) override {
        auto p=owners.find(&c);
        if(p==owners.end())return {};
        return {slots[p->second].id,uint64_t(source)+1};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b) override {
        if(!(extra && e.kind==BT_HOOK_BEFORE) && e.kind!=BT_HOOK_PREPARED && e.kind!=BT_HOOK_AFTER && e.kind!=BT_HOOK_WRITEBACK)return true;
        if(!trace || e.phase<0 || e.phase>2)return false;
        for(auto& s:slots)s.cursor=0;
        for(int j=0;j<b.size();++j) {
            btSolverRowSample row;
            if(!b.read(j,row))return false;
            auto it=ids.find(row.key.owner);
            if(it==ids.end())return false;
            auto& s=slots[it->second];
            auto& t=trace[it->second];
            auto& a=t.input;
            const unsigned k=s.cursor++;
            if(k>=D6PREP_MAX_ROWS || unsigned(row.source)>=D6PREP_MAX_ROWS ||
               row.key.row!=unsigned(row.source)+1 || unsigned(e.backend)!=t.backend)return false;
            if(e.kind==BT_HOOK_PREPARED) {
                if(k!=a.count)return false;
                t.group=e.group;t.native_float=e.nativeFloat;t.interleaved=e.interleaved;
                a.backend_to_active[k]=unsigned(row.source);
                ++a.count;
                for(int side=0;side<2;++side)for(int v=0;v<3;++v) {
                    t.prepared[k][side*6+v]=row.linear[side][v];
                    t.prepared[k][side*6+3+v]=row.angular[side][v];
                }
            } else {
                if(e.group!=t.group || k>=a.count || a.backend_to_active[k]!=unsigned(row.source))return false;
                if(e.kind==BT_HOOK_BEFORE) {
                    auto& v=extra[it->second].rows[row.source];
                    v.rhs[e.phase]=row.rhs;v.diagonal[e.phase]=row.diagonal;
                    v.multiplier[e.phase]=row.velocityMultiplier;
                    for(int side=0;side<2;++side)for(int z=0;z<3;++z){
                        v.jacobian[e.phase][side*6+z]=row.linear[side][z];
                        v.jacobian[e.phase][side*6+3+z]=row.angular[side][z];
                    }
                }else if(e.kind==BT_HOOK_AFTER) {
                    if(!k)++t.iterations;
                    a.phases|=1u<<e.phase;
                    a.total[e.phase][k]=row.impulse;
                } else {
                    t.final_total[k]=row.impulse;
                    t.sampled=1;
                }
            }
        }
        for(size_t i=0;i<slots.size();++i)
            if(slots[i].cursor && slots[i].cursor!=trace[i].input.count)return false;
        return true;
    }
    D6Status finish() {
        for(size_t i=0;i<slots.size();++i) {
            auto& s=slots[i];
            auto& t=trace[i];
            auto& j=s.entry->joint;
            d6::JointInfo x;
            if(auto rc=j.info(x))return rc;
            if(x.lastStatus)return x.lastStatus;
            if(x.id!=s.id || backend(x.backend)!=s.route || x.completed<=s.completed)return D6X_NO_SAMPLE;
            t.revision=x.revision;t.completed=s.completed=x.completed;
            if(auto rc=j.lastPlan(t.plan))return rc;
            if(t.plan.active.count && (!t.sampled || !t.input.phases))return D6X_NO_SAMPLE;
            if(auto rc=s.entry->projection.project(&t.plan,sizeof(t.plan),&t.input,sizeof(t.input),
                                                    &t.result,sizeof(t.result)))return rc;
            if(extra)if(auto rc=publishDetails(extra[i],*s.entry,t))return rc;
        }
        return D6_OK;
    }
};

D6Status observedStep(bool detailed,H w,const D6XStepV2* p,uint32_t n,const H* handles,uint32_t count,
                    void* out,uint32_t bytes,uint32_t capacity) {
    if(!handles || !count || !out)return D6_INVALID;
    if(bytes!=(detailed?sizeof(D6KTraceV2):sizeof(D6PTraceV2)))return D6_BUFFER_SIZE;
    return drive(w,p,n,[&](Context& c,const D6XStepV2& request,btScalar dt)->D6Status {
        const uint64_t need=uint64_t(count)*request.substeps;
        if(need>capacity || need>SIZE_MAX/bytes)return D6_CAPACITY;
        TraceObserver watch;
        for(unsigned k=0;k<count;++k) {
            auto it=c.joints.find(handles[k]);
            if(it==c.joints.end() || !it->second.joint.alive())return D6X_STALE;
            auto& e=it->second;
            if(!e.projection.project || (detailed && e.sweeps<0))return D6_UNSUPPORTED;
            d6::JointInfo info;
            if(auto rc=e.joint.info(info))return rc;
            if(!info.enabled || info.broken)return D6X_NO_SAMPLE;
            auto* owner=e.joint.coordinate();
            if(!owner || !owner->getPhysXTgsSettings().m_disablePreprocessing)return d6::D6_HOST_REJECTED;
            if(!watch.owners.emplace(owner,k).second || !watch.ids.emplace(info.id,k).second)return D6_INVALID;
            watch.slots.push_back({&e,info.id,backend(info.backend),info.completed});
        }
        std::vector<D6KTraceV2> details(detailed?size_t(need):0);
        std::vector<D6PTraceV2> buffer(detailed?size_t(count):size_t(need));
        for(uint32_t i=0;i<request.substeps;++i) {
            if(detailed){
                watch.extra=details.data()+size_t(i)*count;
                std::fill(buffer.begin(),buffer.end(),D6PTraceV2{});
            }
            watch.trace=buffer.data()+(detailed?0:size_t(i)*count);
            for(unsigned k=0;k<count;++k) {
                auto& v=watch.trace[k];
                auto& s=watch.slots[k];
                v.version=D6P_ABI_V2;v.size=sizeof v;v.id=s.id;v.backend=s.route;v.substep=i+1;
                const auto* owner=s.entry->joint.coordinate();
                if(!owner)return D6X_STALE;
                v.disabled_host_preprocessing=owner->getPhysXTgsSettings().m_disablePreprocessing;
                if(!v.disabled_host_preprocessing)return d6::D6_HOST_REJECTED;
                v.input.version=D6P_ABI_V2;v.input.size=sizeof v.input;
            }
            if(auto rc=protectedStep(c,[&]() -> D6Status {
                if(btStepWithSolverHooks(c.world,watch,dt,1,dt)!=1)return failure(c);
                return watch.finish();
            }))return rc;
        }
        if(detailed)std::memcpy(out,details.data(),bytes*size_t(need));
        else std::memcpy(out,buffer.data(),bytes*size_t(need));
        return D6_OK;
    });
}

D6Status mappedStep(H w,const D6XStepV2* p,uint32_t n,const H* h,uint32_t m,D6PTraceV2* t,uint32_t b,uint32_t c) {
    return observedStep(false,w,p,n,h,m,t,b,c);
}
D6Status backendStep(H w,const D6XStepV2* p,uint32_t n,const H* h,uint32_t m,D6KTraceV2* t,uint32_t b,uint32_t c) {
    return observedStep(true,w,p,n,h,m,t,b,c);
}
D6Status chooseStored(H world,uint32_t value) {
    if(value>1)return D6_INVALID;
    return visit(world,[&](Context& c)->D6Status{
        if(c.stored==bool(value))return D6_OK;
        c.collect();
        for(auto& j:c.joints)if(j.second.sweeps>=0){
            if(auto rc=j.second.joint.rowPolicy(value!=0))return rc;
        }
        c.stored=value!=0;
        return D6_OK;
    });
}
D6Status readRows(H world,H joint,D6RTraceV2* out,uint32_t bytes){
    return publish(out,bytes,[&](D6RTraceV2& t){
        return accessJoint(world,joint,[&](Context&,Owned& e)->D6Status{
            bool stored=false;
            if(auto rc=e.joint.rowSample(stored))return rc;
            auto* ext=dynamic_cast<btBackendPreparation*>(e.joint.coordinate());
            if(!ext)return D6_UNSUPPORTED;
            t.version=D6R_ABI_V2;t.size=sizeof t;t.stored=stored;
            for(unsigned i=0;i<D6PREP_MAX_ROWS;++i){
                auto* p=ext->prepared1D(int(i));
                if(!p)break;
                const auto& q=p->program;
                if(!p->ready || q.failed || !q.calls ||
                   q.calls!=unsigned(p->positionCount+p->velocityCount))return D6X_NO_SAMPLE;
                auto& v=t.rows[t.count++];
                v.kernel=q.mode;v.calls=q.calls;v.variant=q.variant;
                v.position_calls=p->positionCount;v.velocity_calls=p->velocityCount;
                v.previous=q.previous;v.total=q.total;
                v.stored_delta=btScalar(q.total-q.previous);v.residual=q.residual;
                v.linear0=q.scale[0];v.linear1=q.scale[1];
            }
            if(!t.count)return D6X_NO_SAMPLE;
            return D6_OK;
        });
    });
}
D6Status cacheMode(H w,H j,const D6COptionsV2* cfg,uint32_t size,bool ordered) {
    if(!cfg)return D6_INVALID;
    if(size!=sizeof *cfg || cfg->size!=size)return D6_BUFFER_SIZE;
    if(cfg->version!=D6C_ABI_V2)return D6_ABI_MISMATCH;
    const auto flags=cfg->flags;
    constexpr unsigned mask=((D6_REUSE_ANISOTROPIC_ROLLING_FRICTION<<1)-1u) &
        ~(D6_REUSE_SINGLE_STAGE|D6_REUSE_RESTART_VELOCITY|D6_REUSE_WARM_START|D6_REUSE_STORED_DELTA);
    if((flags&~7u) || ((flags&D6C_APPLY)&&!(flags&D6C_CACHE)) || (cfg->reuse_flags&~mask))
        return D6_INVALID;
    return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
        auto& s=Access::state(e.joint);
        if(ordered && (!s.jPolicy || !d6n::environment()))return D6_UNSUPPORTED;
        std::unique_ptr<D6WTraceV2[]> store;
        if(ordered && (!s.common || !s.common->ordered))store.reset(new D6WTraceV2[2]{});
        if(auto rc=e.joint.cachePolicy(j,*cfg,e.projection))return rc;
        if(bool(s.common->ordered)!=ordered){
            if(s.common->sampled || s.common->published || s.advanced->cache.valid)
                s.dropCache(D6_REUSE_SOLVER_POLICY_CHANGED);
            s.common->ordered=std::move(store);
        }
        return D6_OK;
    });
}
#include "warm_api.inc"
D6Status historyReport(H w,H j,D6CReportV2* t,uint32_t size) {
    return publish(t,size,[&](D6CReportV2& value){
        return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.readCache(&value,nullptr);});
    });
}
D6Status historySnapshot(H w,H j,D6CSnapshotV2* t,uint32_t size) {
    return publish(t,size,[&](D6CSnapshotV2& value){
        return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.readCache(nullptr,&value);});
    });
}
D6Status historyClear(H w,H j) {
    return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.clearCacheHistory();});
}
static D6Status runPhases(H w,const D6TOptionsV2* opt,uint32_t bytes,const D6XStepV2* tick,uint32_t size,bool ordered,bool continuous=false,unsigned spatial=0){
    if(auto rc=check(opt,bytes))return rc;
    const auto o=*opt;
    const bool cross=o.flags&D6T_INTERLEAVED;
    if(cross && (!(o.flags&D6T_NATIVE) ||
       (!o.position_iterations && (o.flags&D6T_RESTART))))return D6_UNSUPPORTED;
    if((!cross && !o.position_iterations) || !o.velocity_iterations ||
       uint64_t(o.position_iterations)+o.velocity_iterations>uint64_t(std::numeric_limits<int>::max()))
        return D6X_RANGE;
    if((o.flags&0xf80u) && (!(o.flags&D6T_CONTACTS) || !(o.flags&D6T_RESTART)))return D6_UNSUPPORTED;
    if(cross && (o.flags&D6T_CONTACTS) && !(o.flags&D6T_RESTART))return D6_UNSUPPORTED;
    if((o.flags&D6T_ANISOTROPIC_ROLLING) && !(o.flags&D6T_TORSION))return D6_UNSUPPORTED;
    if((o.flags&D6T_CONTACTS) && (o.flags&D6T_WARM))return D6_UNSUPPORTED;
    if((o.flags&~4095u) || ((o.flags&D6T_CONTACTS) && !(o.flags&D6T_NATIVE)))return D6_INVALID;
    if(btTwo::current)return D6_BUSY;
    return drive(w,tick,size,[&](Context& c,const D6XStepV2& step,btScalar dt)->D6Status{
        auto& world=c.world;
        c.collect();
        const auto& info=world.getSolverInfo();
        if(info.m_splitImpulse || (info.m_solverMode&(SOLVER_USE_WARMSTARTING|SOLVER_RANDMIZE_ORDER)) ||
           !world.getConstraintSolver() ||
           world.getConstraintSolver()->getSolverType()!=BT_SEQUENTIAL_IMPULSE_SOLVER)return D6_UNSUPPORTED;
        d6rhs::Plan plan;
        if(c.joints.size()>1){
            plan.owners.reserve(c.joints.size());
            plan.stage.reserve(c.joints.size());
            plan.motion.reserve(c.joints.size());
            plan.history.reserve(2*c.joints.size());
        }
        plan.world=&world;plan.solver=world.getConstraintSolver();
        plan.positions=int(o.position_iterations);plan.velocities=int(o.velocity_iterations);
        plan.interleaved=cross;
        plan.spatial=spatial;plan.ordered=ordered;plan.continuous=continuous;
        if(ordered && !d6n::environment())return D6_UNSUPPORTED;
        plan.single=cross && !o.position_iterations;
        plan.kinematicContacts=o.flags&D6T_KINEMATIC_CONTACTS;
        plan.contactMotion=o.flags&D6T_CONTACT_MOTION;
        plan.torsion=o.flags&D6T_TORSION;
        plan.anisotropic=o.flags&D6T_ANISOTROPIC;
        plan.anisotropicRolling=o.flags&D6T_ANISOTROPIC_ROLLING;
        plan.native=o.flags&D6T_NATIVE;plan.contacts=o.flags&D6T_CONTACTS;
        plan.flags=o.flags;plan.restart=o.flags&D6T_RESTART;plan.warm=o.flags&D6T_WARM;
        plan.allowScaled=o.flags&D6T_ALLOW_SCALED;plan.kinematic=o.flags&D6T_KINEMATIC;
        for(auto& item:c.joints)if(item.second.sweeps>=0){
            auto* q=item.second.joint.coordinate();
            if(q){
                if(ordered && q->isEnabled() && !q->isPhysXBroken()){
                    const auto& s=Access::state(item.second.joint);
                    if(spatial==D6Z_RHS32 || spatial==D6Z_ISLAND32){
                        if(s.jPolicy!=D6J_SOURCE32)return D6_UNSUPPORTED;
                        if(spatial==D6Z_ISLAND32)for(const auto& e:s.ends)
                            if(e.body && e.body->getCcdMotionThreshold()!=0)return D6_UNSUPPORTED;
                    } else if(spatial && s.jPolicy!=D6J_MIXED64 && s.jPolicy!=D6J_HOST64)return D6_UNSUPPORTED;
                    if(!s.jPolicy || (s.common && s.common->options.flags && !s.common->ordered))
                        return D6_UNSUPPORTED;
                }
                plan.owners.insert(q);
            }
        }
        if(plan.owners.empty())return D6_UNSUPPORTED;
        plan.preflight=[&](){
            if(plan.solver!=world.getConstraintSolver() ||
                ((plan.kinematic || plan.native) && !world.getSimulationIslandManager()->getSplitIslands()))return false;
            bool external=false,tgs=false;
            if(cross && (info.m_splitImpulse || (info.m_solverMode&(SOLVER_USE_WARMSTARTING|SOLVER_RANDMIZE_ORDER))))return false;
            const btVector3 one(1,1,1),zero(0,0,0);
            for(int i=0;i<world.getNumConstraints();++i){
                auto* a=world.getConstraint(i);
                if(!a->isEnabled() || a->isPhysXBroken())continue;
                if(cross && a->getOverrideNumSolverIterations()>0)return false;
                const auto route=world.getConstraintBackend(a);
                if(route==BT_CONSTRAINT_BACKEND_PHYSX_TGS){
                    if(!cross || plan.owners.count(a) || dynamic_cast<btBackendPreparation*>(a))return false;
                    tgs=true;
                }else if(route!=BT_CONSTRAINT_BACKEND_BULLET)return false;
                else if(plan.owners.count(a)){
                    external=true;
                    if(a->getOverrideNumSolverIterations()>0 || a->getJointFeedback() ||
                       a->getBreakingImpulseThreshold()!=SIMD_INFINITY)return false;
                }else{
                    // Exact classes only. A derived class may synthesize arbitrary
                    // rows. Never guess its velocity RHS from its constraint enum.
                    const auto& t=typeid(*a);
                    if(!plan.native || (t!=typeid(btPoint2PointConstraint) &&
                       t!=typeid(btHingeConstraint) && t!=typeid(btSliderConstraint) &&
                       t!=typeid(btFixedConstraint) && t!=typeid(btGeneric6DofConstraint)))return false;
                    if(t==typeid(btGeneric6DofConstraint) &&
                        static_cast<btGeneric6DofConstraint*>(a)->m_useSolveConstraintObsolete)return false;
                    if(t==typeid(btPoint2PointConstraint) &&
                        static_cast<btPoint2PointConstraint*>(a)->m_useSolveConstraintObsolete)return false;
                }
                for(auto* b:{&a->getRigidBodyA(),&a->getRigidBodyB()}){
                    if(b->getLinearFactor()!=one || b->getAngularFactor()!=one || b->getCcdMotionThreshold()!=0)
                        return false;
                    if(b->isKinematicObject()){
                        const auto& other=(b==&a->getRigidBodyA()?a->getRigidBodyB():a->getRigidBodyA());
                        if(other.isStaticOrKinematicObject() || !(other.getInvMass()>0))return false;
                        if(!plan.kinematic || b->getInvMass()!=0 || b->getInvInertiaDiagLocal()!=zero ||
                           b->getTotalForce()!=zero || b->getTotalTorque()!=zero)return false;
                        for(int j=0;j<3;++j)if(!std::isfinite(b->getLinearVelocity()[j]) ||
                            !std::isfinite(b->getAngularVelocity()[j]) || b->getInvInertiaTensorWorld()[j]!=zero)
                            return false;
                    }
                }
            }
            return !cross || (external && tgs);
        };
        if(!plan.preflight())return D6_UNSUPPORTED;
        struct Pairing {
            btContactSolverInfo& info;
            int batch;
            Pairing(btTwo::Session& p,btContactSolverInfo& i):info(i),batch(i.m_minimumSolverBatchSize){
                if(p.kinematic || p.native)info.m_minimumSolverBatchSize=1;
                btTwo::current=&p;
            }
            ~Pairing(){btTwo::current=nullptr;info.m_minimumSolverBatchSize=batch;}
        } pairing(plan,world.getSolverInfo());
        for(unsigned sub=0;sub<step.substeps;++sub){
            plan.axes.clear();plan.ordinal=0;plan.stage.clear();plan.motion.clear();plan.cuts.clear();plan.history.clear();
            if(auto rc=protectedStep(c,[&]{return runOne(c,dt);}))return rc;
        }
        return D6_OK;
    });
}
D6Status phaseStep(H w,const D6TOptionsV2* opt,uint32_t bytes,const D6XStepV2* tick,uint32_t size){
    return runPhases(w,opt,bytes,tick,size,false);
}
D6Status preciseStep(H w,const D6TOptionsV2* opt,uint32_t bytes,const D6XStepV2* tick,uint32_t size){
    return runPhases(w,opt,bytes,tick,size,true);
}
D6Status spatialStep(H w,const D6TOptionsV2* opt,uint32_t bytes,const D6XStepV2* tick,uint32_t size,uint32_t mode){
    if(mode!=D6Z_ISLAND32 && mode!=D6Z_RHS32 && mode!=D6Z_GRID32 && mode!=D6Z_RELATIVE64)return D6_INVALID;
    if(auto rc=check(opt,bytes))return rc;
    if(mode==D6Z_RHS32 && (opt->flags&(D6T_INTERLEAVED|D6T_CONTACTS)))return D6_UNSUPPORTED;
    if(sizeof(btScalar)!=8 || ((mode==D6Z_GRID32 || mode==D6Z_ISLAND32) &&
       (opt->flags&(D6T_NATIVE|D6T_INTERLEAVED|D6T_CONTACTS))))return D6_UNSUPPORTED;
    return runPhases(w,opt,bytes,tick,size,true,true,mode);
}
D6Status spatialRead(H w,H j,D6ZInfoV2* out,uint32_t n){
    return publish(out,n,[&](D6ZInfoV2& v){
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
            const auto& s=Access::state(e.joint);
            if(!s.continuous || !s.spatial || !s.spatial->mode)return D6X_NO_SAMPLE;
            D6TTraceV2 phase{};
            if(auto rc=e.joint.phaseSample(phase))return rc;
            v=*s.spatial;v.completed=phase.completed;
            return D6_OK;
        });
    });
}
D6Status continuousStep(H w,const D6TOptionsV2* opt,uint32_t bytes,const D6XStepV2* tick,uint32_t size){
    return runPhases(w,opt,bytes,tick,size,true,true);
}
D6Status continuousRead(H w,H j,D6VTraceV2* out,uint32_t n){
    return publish(out,n,[&](D6VTraceV2& v){
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
            const auto& s=Access::state(e.joint);
            if(!s.continuous || !s.phasePrecision || !s.poses)return D6X_NO_SAMPLE;
            v.version=D6V_ABI_V2;v.size=sizeof v;v.paired=*s.phasePrecision;
            v.body[0]=s.poses[0];v.body[1]=s.poses[1];
            return e.joint.phaseSample(v.paired.phase);
        });
    });
}
D6Status preciseRead(H w,H j,D6HTraceV2* out,uint32_t n){
    return publish(out,n,[&](D6HTraceV2& v){
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
            const auto& s=Access::state(e.joint);
            if(!s.phasePrecision)return D6X_NO_SAMPLE;
            v=*s.phasePrecision;
            return e.joint.phaseSample(v.phase);
        });
    });
}
D6Status readPhase(H w,H j,D6TTraceV2* out,uint32_t n) {
    return publish(out,n,[&](D6TTraceV2& v) {
        return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.phaseSample(v);});
    });
}
} // private
D6Status couple(H w,btPhysXCouplingConstraint& link,H a,H b) noexcept {
    return visit(w,[&](Context& c)->D6Status {
        bool found=false;
        for(int i=0;i<c.world.getNumConstraints();++i)if(c.world.getConstraint(i)==&link)found=true;
        if(!found || (a && c.world.getConstraintBackend(&link)!=BT_CONSTRAINT_BACKEND_PHYSX_TGS))
            return D6_INVALID;
        if((!a)!=(!b) || (a && a==b))return D6_INVALID;
        btPhysXD6Constraint* ref[2]{};uint64_t id[2]{};
        for(int i=0;a && i<2;++i){
            auto it=c.joints.find(i?b:a);
            if(it==c.joints.end() || !(ref[i]=it->second.joint.coordinate()))return D6X_STALE;
            id[i]=d6::LifecycleAccess::state(it->second.joint).diag.id;
            auto& end=i?link.getRigidBodyB():link.getRigidBodyA();
            if((&ref[i]->getRigidBodyA()!=&end)==(&ref[i]->getRigidBodyB()!=&end))return D6_INVALID;
        }
        if(a && (!id[0] || !id[1] || id[0]==id[1]))return D6_INVALID;
        if(link.getReference(0)==ref[0] && link.getReference(1)==ref[1]){
            if(!a)return D6_OK;
            btConstraintDescription desc;
            uint64_t label=1;
            while(label==id[0] || label==id[1])++label;
            if(link.writeDescription(label,btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY),
                    btConstraintObjectRef(2,BT_CONSTRAINT_RIGID_BODY),desc).isOk() && desc.m_constraintReferences.size()==2 &&
               desc.m_constraintReferences[0]==id[0] && desc.m_constraintReferences[1]==id[1])return D6_OK;
        }
        bool ok=false;
        if(auto* gear=dynamic_cast<btPhysXGearConstraint*>(&link))
            ok=gear->setHinges(ref[0],ref[1],id[0],id[1]).isOk();
        else if(auto* rack=dynamic_cast<btPhysXRackAndPinionConstraint*>(&link))
            ok=rack->setJoints(ref[0],ref[1],id[0],id[1]).isOk();
        if(!ok)return D6_INVALID;
        // Never reuse a projection across a change of coordinate source.
        for(auto& kv:c.joints)d6::LifecycleAccess::state(kv.second.joint).dropCache(D6_REUSE_TOPOLOGY_CHANGED);
        return D6_OK;
    });
}

extern "C" D6Status d6r_protect(H w,uint32_t mode){
    if(mode>D6LR_REQUEST)return D6_INVALID;
    return visit(w,[&](Context& c)->D6Status {
        if(c.quarantined)return D6_INTERNAL;
        c.whole=mode==D6LR_REQUEST;
        c.life.active=mode!=D6LR_OFF;
        return D6_OK;
    });
}
extern "C" D6Status d6lr_query(uint32_t v,uint32_t bytes,D6LRHostV2* out){
    if(!out)return D6_INVALID;
    if(v!=D6LR_ABI_V2)return D6_ABI_MISMATCH;
    if(bytes!=sizeof(*out))return D6_BUFFER_SIZE;
    *out={v,bytes,d6r_protect,[](H w,uint32_t* mode)->D6Status {
        if(!mode)return D6_INVALID;
        return visit(w,[&](Context& c)->D6Status {
            *mode=c.whole?uint32_t(D6LR_REQUEST):c.life.active;
            return D6_OK;
        });
    },restoreMapped};
    return D6_OK;
}

extern "C" D6Status d6l_query(uint32_t version,uint32_t bytes,D6LHostV2* out){
    if(!out)return D6_INVALID;
    if(version!=D6L_ABI_V2)return D6_ABI_MISMATCH;
    if(bytes!=sizeof(*out))return D6_BUFFER_SIZE;
    if(btTwo::lifecycleVersion()!=version)return D6_UNSUPPORTED;
    *out=D6LHostV2{version,bytes,
        [](H w,H j,uint32_t n){
            return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.setHistoryCapacity(n);});
        },
        [](H w,H j,D6LSampleV2* dst,uint32_t stride,uint32_t cap,uint32_t* count)->D6Status {
            if(!count || (!dst && cap))return D6_INVALID;
            if(stride!=sizeof(*dst))return D6_BUFFER_SIZE;
            return accessJoint(w,j,[&](Context&,Owned& e)->D6Status {
                auto& s=d6::LifecycleAccess::state(e.joint);
                *count=uint32_t(s.samples.size());
                if(!dst)return D6_OK;
                if(cap<*count)return D6_CAPACITY;
                for(uint32_t i=0;i<*count;++i){
                    const auto& r=s.samples[(s.head+i)%s.samples.size()];
                    D6LSampleV2 item{};
                    item.sequence=r.sequence;item.revision=r.revision;
                    item.backend=backend(r.backend);item.broken=r.broken;item.dt=r.dt;
                    for(int k=0;k<3;++k){
                        item.force[0][k]=r.forceA[k];item.force[1][k]=r.forceB[k];
                        item.torque[0][k]=r.torqueA[k];item.torque[1][k]=r.torqueB[k];
                        item.linear_impulse[0][k]=r.linearImpulseA[k];item.linear_impulse[1][k]=r.linearImpulseB[k];
                        item.angular_impulse[0][k]=r.angularImpulseA[k];item.angular_impulse[1][k]=r.angularImpulseB[k];
                        item.host_linear_impulse[k]=r.hostLinearImpulse[k];
                        item.host_angular_impulse[k]=r.hostAngularImpulse[k];
                    }
                    dst[i]=item;
                }
                return D6_OK;
            });
        },
        [](H w,uint32_t enable)->D6Status {
            if(enable>1)return D6_INVALID;
            return visit(w,[&](Context& c)->D6Status {
                if(c.quarantined)return D6_INTERNAL;
                c.whole=false;c.life.active=enable;return D6_OK;
            });
        },
        [](H w,D6LStatsV2* p,uint32_t n){
            return publish(p,n,[&](D6LStatsV2& v){
                return visit(w,[&](Context& c)->D6Status {v=c.life;return D6_OK;});
            });
        },
        [](H w,const char* p){return storeState(w,p,false);},
        [](H w,const char* p){return storeState(w,p,true);}
    };
    return D6_OK;
}

// The same native V1 custom constraint feeds both host routes. Tree handles
// are never accepted as ordinary body handles by the rigid session tables.
struct TreeWorld::Impl {
    using S=d6::LifecycleAccess::State;
    Lease lease;
    d6::Session session;
    const std::thread::id thread=std::this_thread::get_id();
    bool inside=false;
    TreeStats counters;
    std::map<H,d6::Joint> joints;
    std::vector<const btTypedConstraint*> skipped;
    static S& state(d6::Joint& j){return d6::LifecycleAccess::state(j);}
    struct Motor {
        H key;
        S* identity;
        d6::JointInfo diag;
        d6::Backend backend;
        bool enabled,broken,hasCover,repairRefs,suppressed;
        btQuaternion cover;
        D6InputV1 input;
        D6BatchV1 batch;
        btPhysXTgsFeedback feedback;
        btScalar applied,force,torque;
        unsigned limit;
        size_t size,head;
        std::vector<d6::ImpulseSample> ring;
        Motor(H id,S& s,bool single):key(id),identity(&s),diag(s.diag),backend(s.backend()),
            enabled(s.owner()->isEnabled()),broken(s.owner()->isBroken()),hasCover(s.hasCover),
            repairRefs(s.repairRefs),suppressed(hasRef(s.owner()->getRigidBodyA(),s.owner())),
            cover(s.cover),input(s.latest),batch(s.batch),feedback(s.owner()->getPhysXTgsFeedback()),
            applied(s.owner()->internalGetAppliedImpulse()),force(s.owner()->getCommonParameters().m_breakForce),
            torque(s.owner()->getCommonParameters().m_breakTorque),
            limit(s.limit),size(s.samples.size()),head(s.head){
            if(!single)ring=s.samples;
            else if(size && size==limit)ring.push_back(s.samples[head]);
        }
        bool matches(Impl& c) const {
            auto it=c.joints.find(key);
            if(it==c.joints.end() || !it->second.alive())return false;
            auto& s=state(it->second);
            return identity==&s && s.attached() && s.backend()==backend && s.limit==limit &&
                s.diag.revision==diag.revision && s.owner()->getCommonParameters().m_breakForce==force &&
                s.owner()->getCommonParameters().m_breakTorque==torque;
        }
        void apply(bool single) const {
            auto& s=*identity;auto* q=s.owner();
            if(q->isBroken() && !broken)q->repair();
            if(!q->isBroken() && broken){
                btPhysXTgsFeedback f;f.m_broken=true;q->onPhysXTgsFeedback(f);
            }
            q->onPhysXTgsFeedback(feedback);q->internalSetAppliedImpulse(applied);
            q->setEnabled(enabled);
            if(hasRef(q->getRigidBodyA(),q)!=suppressed)
                for(auto* b:{&q->getRigidBodyA(),&q->getRigidBodyB()}){
                    if(suppressed)b->addConstraintRef(q);else b->removeConstraintRef(q);
                }
            s.repairRefs=repairRefs;s.latched=s.masked=s.rawValid=s.framesValid=false;
            s.hasCover=hasCover;s.cover=cover;s.diag=diag;
            s.latest=input;s.batch=batch;s.head=head;
            if(single){s.samples.resize(size);if(!ring.empty())s.samples[head]=ring.front();}
            else s.samples=ring;
        }
    };
    struct Snapshot {
        std::shared_ptr<D6TreeSnapshot> trees;
        std::vector<Motor> motors;
        struct Body {int index;btRigidBody* identity;d6::detail::ActorState actor;};
        std::vector<Body> bodies;
        btScalar carry=0,fixed=0;
        bool single=false;
        int count=0;
        D6Status capture(TreeWorld& w,Impl& c,bool one){
            single=one;
            // Native peers, contacts, scripts and kinematic targets have
            // independent state and are outside this transaction domain.
            if(c.joints.empty() || int(c.joints.size())!=w.getNumConstraints()+w.getNumTgsConstraints())
                return D6_UNSUPPORTED;
            trees=D6TreeSnapshot::capture(w);
            if(!trees)return D6_UNSUPPORTED;
            count=w.getNumCollisionObjects();carry=w.m_localTime;fixed=w.m_fixedTimeStep;
            for(int i=0;i<count;++i){
                auto* object=w.getCollisionObjectArray()[i];
                auto* b=btRigidBody::upcast(object);
                if(!b){
                    if(object->getInternalType()!=btCollisionObject::CO_FEATHERSTONE_LINK)return D6_UNSUPPORTED;
                    continue;
                }
                if(b->getMotionState() || b->isKinematicObject() || !b->getBroadphaseHandle() ||
                   b->getBroadphaseHandle()->m_collisionFilterMask!=0)return D6_UNSUPPORTED;
                bodies.emplace_back();
                auto& dst=bodies.back();dst.index=i;dst.identity=b;dst.actor.id=i+1;
                if(!dst.actor.capture(w,*b))return D6_UNSUPPORTED;
            }
            motors.reserve(c.joints.size());size_t budget=262144;
            for(auto& kv:c.joints){
                if(!kv.second.alive())return D6X_STALE;
                auto& s=state(kv.second);
                if(!one){if(s.limit>budget)return D6_CAPACITY;budget-=s.limit;}
                motors.emplace_back(kv.first,s,one);
            }
            return D6_OK;
        }
        bool matches(TreeWorld& w,Impl& c) const {
            if(!trees || count!=w.getNumCollisionObjects() || motors.size()!=c.joints.size() ||
               int(motors.size())!=w.getNumConstraints()+w.getNumTgsConstraints() || !trees->matches(w))return false;
            for(auto& m:motors)if(!m.matches(c))return false;
            for(auto& b:bodies)if(w.getCollisionObjectArray()[b.index]!=b.identity ||
                !b.actor.matches(w,*b.identity) || b.identity->getMotionState() ||
                b.identity->getBroadphaseHandle()->m_collisionFilterMask!=0)return false;
            return true;
        }
        bool apply(TreeWorld& w,Impl& c) const {
            if(!matches(w,c))return false;
            for(auto& m:motors)m.apply(single);
            for(auto& b:bodies)if(!b.actor.apply(w,*b.identity))return false;
            trees->apply(w);w.m_localTime=carry;w.m_fixedTimeStep=fixed;
            return true;
        }
    };
    std::unique_ptr<Snapshot> saved;
    void collect(){
        for(auto it=joints.begin();it!=joints.end();)
            if(!it->second.alive())it=joints.erase(it);else ++it;
    }
    D6Status run(TreeWorld& w,btScalar dt){
        skipped.reserve(w.getNumTgsConstraints());
        for(auto& e:joints)state(e.second).checkpoint(dt);
        D6Status rc=d6::D6_HOST_REJECTED;
        try {
            const int n=w.btPhysXArticulationDynamicsWorld::stepSimulation(dt,1,dt);
            if(n==1 && w.getArticulationStatus().isOk() && w.getContactRouting().getStatus().isOk() &&
               w.getConstraintLifecycle().getStatus().isOk())rc=D6_OK;
        } catch(...){rc=D6_INTERNAL;}
        for(auto& e:joints){
            if(!e.second.alive())rc=D6X_STALE;
            else if(auto bad=state(e.second).diag.lastStatus)rc=bad;
        }
        auto less=std::less<const btTypedConstraint*>();
        D6TreeSnapshot::skipped(w,skipped);
        std::sort(skipped.begin(),skipped.end(),less);
        for(auto& e:joints)if(e.second.alive()){
            auto& s=state(e.second);
            // The lifecycle can ask for a preview on a sleeping link before
            // the extended solver skips it. Do not publish that as a solve.
            if(!rc && s.linked() && s.diag.hasLastBatch && std::binary_search(skipped.begin(),skipped.end(),s.owner(),less)){
                s.diag.hasLastBatch=false;s.cover=s.savedCover;s.hasCover=s.savedCoverValid;
            }
            s.finish(rc==D6_OK,dt);
        }
        return rc;
    }
};
TreeWorld::~TreeWorld(){ctx_.reset();}
uint32_t TreeWorld::version() noexcept {return D6A_ABI_V2;}
D6Status TreeWorld::bind(H session) noexcept {
    try{
        if(ctx_ || getConstraintLifecycle().busy())return D6_BUSY;
        auto c=std::make_shared<Impl>();
        if(auto rc=impl::pin(session,c->session))return rc;
        c->lease.session=session;
        // Keep provider ownership and raw D6 construction. Rigid-only row
        // preprocessing has no access to the coupled tree inverse response.
        d6::ProviderAccess::raw(c->session);
        ctx_=std::move(c);
        return D6_OK;
    }catch(...){return D6_INTERNAL;}
}
template<class F>D6Status TreeWorld::access(F fn) noexcept {
    if(!ctx_)return D6_NOT_LOADED;
    auto& c=*ctx_;
    if(c.thread!=std::this_thread::get_id() || c.inside || getConstraintLifecycle().busy())return D6_BUSY;
    if(c.counters.poisoned)return D6_INTERNAL;
    struct Exit {bool& in;~Exit(){in=false;}} guard{c.inside};
    c.inside=true;
    try{return fn(c);}catch(...){return D6_INTERNAL;}
}
template<class F>D6Status TreeWorld::use(H id,F fn) noexcept {
    return access([&](Impl& c)->D6Status{
        auto i=c.joints.find(id);
        if(i==c.joints.end() || !i->second.alive())return D6X_STALE;
        return fn(i->second);
    });
}
D6Status TreeWorld::defaults(d6::Parameters& p) noexcept {
    return access([&](Impl& c){return d6::Parameters::defaults(c.session,p);});
}
D6Status TreeWorld::create(uint64_t id,d6::ArticulationEndpoint a,d6::ArticulationEndpoint b,
                           const d6::Parameters& p,d6::Backend backend,H& out) noexcept {
    return access([&](Impl& c)->D6Status {
        c.collect();H key=impl::token();
        if(!key)return D6_CAPACITY;
        auto& j=c.joints[key];
        if(auto rc=j.createArticulation(c.session,*this,id,a,b,p,backend)){c.joints.erase(key);return rc;}
        Impl::state(j).trackedTree=true;out=key;
        return D6_OK;
    });
}
D6Status TreeWorld::destroy(H id) noexcept {
    return access([&](Impl& c)->D6Status{
        auto i=c.joints.find(id);
        if(i==c.joints.end())return D6X_STALE;
        if(!i->second.alive()){c.joints.erase(i);return D6X_STALE;}
        if(auto rc=i->second.destroy())return rc;
        c.joints.erase(i);return D6_OK;
    });
}
D6Status TreeWorld::parameters(H id,d6::Parameters& p) noexcept {
    return use(id,[&](d6::Joint& j){return j.parameters(p);});
}
D6Status TreeWorld::update(H id,const d6::Parameters& p,d6::Backend b) noexcept {
    return use(id,[&](d6::Joint& j){return j.update(p,b);});
}
D6Status TreeWorld::reroute(H id,d6::Backend b) noexcept {
    return use(id,[&](d6::Joint& j){return j.setBackend(b);});
}
D6Status TreeWorld::enable(H id,bool e) noexcept {
    return use(id,[&](d6::Joint& j){return j.setEnabled(e);});
}
D6Status TreeWorld::repair(H id) noexcept {
    return use(id,[&](d6::Joint& j){return j.repair();});
}
D6Status TreeWorld::sleep(H id) noexcept {
    return use(id,[&](d6::Joint& j){return j.sleep();});
}
D6Status TreeWorld::wake(H id) noexcept {
    return use(id,[&](d6::Joint& j){return j.wake();});
}
D6Status TreeWorld::thresholds(H id,btScalar f,btScalar t) noexcept {
    return use(id,[&](d6::Joint& j){return j.setBreakForce(f,t);});
}
D6Status TreeWorld::capacity(H id,unsigned n) noexcept {
    return use(id,[&](d6::Joint& j){return j.setHistoryCapacity(n);});
}
D6Status TreeWorld::history(H id,std::vector<d6::ImpulseSample>& v) noexcept {
    return use(id,[&](d6::Joint& j){return j.history(v);});
}
D6Status TreeWorld::info(H id,d6::JointInfo& out) noexcept {
    return use(id,[&](d6::Joint& j){return j.info(out);});
}
D6Status TreeWorld::frame(H id,unsigned i,d6::FrameSpace space,D6Pose& p) noexcept {
    return use(id,[&](d6::Joint& j){return j.frame(i,space,p);});
}
D6Status TreeWorld::rows(H id,D6InputV1& in,D6BatchV1& out) noexcept {
    return use(id,[&](d6::Joint& j){return j.lastPrepared(in,out);});
}
D6Status TreeWorld::save() noexcept {
    return access([&](Impl& c)->D6Status{
        c.collect();auto next=std::make_unique<Impl::Snapshot>();
        if(auto rc=next->capture(*this,c,false))return rc;
        c.saved=std::move(next);return D6_OK;
    });
}
D6Status TreeWorld::restore() noexcept {
    return access([&](Impl& c)->D6Status{
        if(!c.saved)return d6::D6_NO_SAMPLE;
        if(!c.saved->matches(*this,c))return D6X_STALE;
        Impl::Snapshot undo;
        if(auto rc=undo.capture(*this,c,false))return rc;
        try{if(c.saved->apply(*this,c))return D6_OK;}catch(...){}
        c.counters.poisoned=true;
        if(undo.apply(*this,c))c.counters.poisoned=false;
        return D6_INTERNAL;
    });
}
D6Status TreeWorld::protect(bool on) noexcept {
    return access([&](Impl& c)->D6Status{
        if(on){c.collect();Impl::Snapshot probe;if(auto rc=probe.capture(*this,c,true))return rc;}
        c.counters.protectedSteps=on;return D6_OK;
    });
}
D6Status TreeWorld::stats(TreeStats& out) noexcept {
    if(!ctx_)return D6_NOT_LOADED;
    if(ctx_->thread!=std::this_thread::get_id() || ctx_->inside)return D6_BUSY;
    out=ctx_->counters;return D6_OK;
}
D6Status TreeWorld::step(btScalar dt,uint32_t n,Accept accept,void* user) noexcept {
    return access([&](Impl& c)->D6Status{
        btScalar nativeTime;float sourceTime;
        if(!n || !d6n::step(dt,nativeTime,sourceTime))return D6_INVALID;
        auto& counts=c.counters;
        if(accept && !counts.protectedSteps)return D6_UNSUPPORTED;
        c.collect();
        for(uint32_t i=0;i<n;++i){
            Impl::Snapshot undo;
            if(counts.protectedSteps)if(auto rc=undo.capture(*this,c,true))return rc;
            D6Status rc=D6_INTERNAL;
            try{
                rc=c.run(*this,dt);
                if(!rc && accept && !accept(user,i))rc=d6::D6_HOST_REJECTED;
            }catch(...){rc=D6_INTERNAL;}
            if(rc){
                ++counts.rejected;
                if(counts.protectedSteps){
                    counts.poisoned=true;
                    if(!undo.apply(*this,c))return D6_INTERNAL;
                    counts.poisoned=false;++counts.rolledBack;
                }
                return rc;
            }
            ++counts.committed;
        }
        return D6_OK;
    });
}
int TreeWorld::stepSimulation(btScalar dt,int n,btScalar fixed){
    if(!ctx_)return btPhysXArticulationDynamicsWorld::stepSimulation(dt,n,fixed);
    if(n<0 || (n && fixed!=dt))return 0;
    return step(dt)==D6_OK?1:0;
}
D6Status World::bind(H& out) noexcept {
    try {
        if(handle_ || getConstraintLifecycle().busy()) return D6_BUSY;
        const H id=impl::token();
        auto& reg=directory();
        std::lock_guard<std::mutex> lock(reg.lock);
        if(!reg.worlds.try_emplace(id,*this).second) return D6_INTERNAL;
        out=handle_=id;
        return D6_OK;
    } catch(...) { return D6_INTERNAL; }
}
D6Status World::track(btRigidBody& body,H& out) noexcept {
    return visit(handle_,[&](Context& c)->D6Status {
        const int index=body.getWorldArrayIndex();
        if(index<0 || index>=getNumCollisionObjects() || getCollisionObjectArray()[index]!=&body) return D6_INVALID;
        for(const auto& b:c.bodies) if(b.second==&body) return D6_BUSY;
        const H id=impl::token();
        if(!c.bodies.emplace(id,&body).second) return D6_INTERNAL;
        out=id;
        return D6_OK;
    });
}
D6Status World::untrack(H body) noexcept {
    return visit(handle_,[=](Context& c)->D6Status {
        for(const auto& e:c.joints)
            if(e.second.bodies[0]==body || e.second.bodies[1]==body) return D6_BUSY;
        if(!c.bodies.erase(body)) return D6X_STALE;
        return D6_OK;
    });
}
D6Status World::unbind() noexcept {
    try {
        auto* c=directory().find(handle_);
        if(!c) return D6X_STALE;
        if(c->inside || getConstraintLifecycle().busy() || !c->joints.empty()) return D6_BUSY;
        directory().erase(handle_);
        handle_=0;
        return D6_OK;
    } catch(...) {return D6_INTERNAL;}
}
#if D6_HOST_BYTES == 8
// Integrate at the existing virtual boundary between position and final velocity.
// All phase snapshots, angular motion, external loads and unconstrained axes stay
// in btScalar. No second world step or post-callback correction is performed.
void World::integrateTransforms(btScalar dt) {
    auto* session=btTwo::get(this);
    if(!session || session->spatial!=D6Z_RHS32){
        d6::World::integrateTransforms(dt);
        return;
    }
    auto& p=d6rhs::plan(*session);
    if(p.native){
        for(int i=0;i<getNumConstraints();++i){
            auto* joint=getConstraint(i);
            if(!joint->isEnabled() || joint->isPhysXBroken() || p.owners.count(joint))continue;
            p.exclude(&joint->getRigidBodyA());
            p.exclude(&joint->getRigidBodyB());
        }
    }
    btAlignedObjectArray<btRigidBody*> host;
    btAlignedObjectArray<btRigidBody*> selected;
    btAlignedObjectArray<btTransform> staged;
    for(int i=0;i<m_nonStaticRigidBodies.size();++i){
        auto* b=m_nonStaticRigidBodies[i];
        const auto mask=p.mask(b);
        auto it=p.axes.find(b);
        const bool turn=it!=p.axes.end() && it->second.axial(b->getAngularVelocity());
        if((!mask && !turn) || !b->isActive() || b->isStaticOrKinematicObject() || !p.motion.count(b)){
            host.push_back(b);
            continue;
        }
        if(b->getCcdMotionThreshold()!=0)throw std::domain_error("CCD is host-owned");
        btTransform next;
        b->predictIntegratedTransform(dt,next);
        for(int k=0;k<3;++k)if(mask&(1u<<k)){
            next.getOrigin()[k]=d6rhs::predict(b->getCenterOfMassPosition()[k],b->getLinearVelocity()[k],dt);
        }
        if(turn){
            double from[12],vel[6]{},to[12];
            btTwo::copyPose(from,b->getCenterOfMassTransform());
            for(int k=0;k<3;++k){
                from[k]=0; // the angular predictor does not use translation
                vel[k+3]=b->getAngularVelocity()[k];
            }
            if(!btTwo::d6vAdvance32(from,vel,dt,to))throw std::domain_error("invalid angular prediction");
            next.setBasis(btMatrix3x3(to[3],to[4],to[5],to[6],to[7],to[8],to[9],to[10],to[11]));
            it->second.rotated=true;
        }
        selected.push_back(b);
        staged.push_back(next);
    }
    if(!selected.size()){
        d6::World::integrateTransforms(dt);
        return;
    }
    for(int i=0;i<selected.size();++i){
        selected[i]->setHitFraction(1);
        selected[i]->proceedToTransform(staged[i]);
    }
    integrateRigidBodyTransforms(host,dt);
}
#endif

void World::removeConstraint(btTypedConstraint* p) {
    // An application can keep the detached Gear/Rack object alive longer
    // than the D6 coordinates it borrowed. Disconnect before it leaves the
    // list that protects those coordinates from premature destruction.
    if(handle_ && p && !getConstraintLifecycle().busy()){
        bool present=false;
        for(int i=0;i<getNumConstraints();++i)if(getConstraint(i)==p){present=true;break;}
        if(auto* link=present?dynamic_cast<btPhysXCouplingConstraint*>(p):nullptr){
            auto* c=directory().find(handle_);
            if(c && !c->inside){
                bool own=false;
                for(auto& kv:c->joints){
                    auto* q=kv.second.joint.coordinate();
                    if(q && (link->getReference(0)==q || link->getReference(1)==q)){
                        own=true;break;
                    }
                }
                if(own && couple(handle_,*link,0,0)!=D6_OK)return;
            }
        }
    }
    d6::World::removeConstraint(p);
    if(handle_) {
        auto* c=directory().find(handle_);
        // Explicit Joint::destroy owns the current entry until the call returns.
        if(c && !c->inside) c->collect();
    }
}
void World::removeRigidBody(btRigidBody* b) {
    d6::World::removeRigidBody(b);
    if(!b || getConstraintLifecycle().busy() || !handle_) return;
    auto* c=directory().find(handle_);
    if(!c) return;
    for(auto i=c->bodies.begin();i!=c->bodies.end();) {
        if(i->second==b) i=c->bodies.erase(i); else ++i;
    }
}
World::~World() {
    if(!handle_) return;
    auto* c=directory().find(handle_);
    if(!c || c->inside || getConstraintLifecycle().busy()) std::terminate();
    c->inside=true;
    for(auto& e:c->joints) {
        if(auto* joint=e.second.joint.coordinate()) d6::World::removeConstraint(joint);
    }
    c->joints.clear();
    directory().erase(handle_);
}
}
namespace impl {
bool hasWorlds() {
    auto& reg=directory();
    std::lock_guard<std::mutex> lock(reg.lock);
    return !reg.worlds.empty();
}
D6Status buildTable(uint32_t n,void* out) {
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6BHostV2))return D6_BUFFER_SIZE;
    const D6BHostV2 table={D6X_ABI_V2,n,sizeof(D6BSampleV2),sizeof(D6BPairV2),
        sampleBuild,createSource,setPair,getPair,relativeSeed};
    std::memcpy(out,&table,sizeof table);return D6_OK;
}



D6Status phaseTable(uint32_t size,void* out) {
    if(!out)return D6_INVALID;
    if(size!=sizeof(D6THostV2))return D6_BUFFER_SIZE;
    if(btTwo::version()!=D6T_ABI_V2 || btTwo::contactVersion()!=D6F_CONTACT_V2)return D6_UNSUPPORTED;
    const D6THostV2 table{D6T_ABI_V2,size,sizeof(D6TOptionsV2),sizeof(D6TTraceV2),
        sizeof(btScalar),0,phaseStep,readPhase};
    std::memcpy(out,&table,sizeof table);return D6_OK;
}
D6Status historyTable(uint32_t size,void* out) {
    if(!out)return D6_INVALID;
    if(size!=sizeof(D6CHostV2))return D6_BUFFER_SIZE;
    if(btCacheVersion()!=D6C_ABI_V2 || d6g_tgs_history_version()!=D6G_TGS_HISTORY_V2)return D6_UNSUPPORTED;
    const D6CHostV2 api={D6C_ABI_V2,size,sizeof(D6COptionsV2),sizeof(D6CReportV2),
        sizeof(D6CSnapshotV2),sizeof(btScalar),configureHistory,historyReport,historySnapshot,historyClear};
    std::memcpy(out,&api,sizeof api);return D6_OK;
}
D6Status rowTable(uint32_t bytes,void* out) {
    if(!out)return D6_INVALID;
    if(bytes!=sizeof(D6RHostV2))return D6_BUFFER_SIZE;
    if(btRowProgramVersion()!=D6R_ABI_V2)return D6_UNSUPPORTED;
    const D6RHostV2 api={D6R_ABI_V2,bytes,sizeof(D6RTraceV2),sizeof(btScalar),chooseStored,readRows};
    std::memcpy(out,&api,sizeof api);return D6_OK;
}
D6Status backendTable(uint32_t bytes,void* out) {
    if(!out)return D6_INVALID;
    if(bytes!=sizeof(D6KHostV2))return D6_BUFFER_SIZE;
    const D6KHostV2 table={D6K_ABI_V2,bytes,sizeof(D6KTraceV2),sizeof(btScalar),createPrepared,backendStep};
    std::memcpy(out,&table,sizeof table);return D6_OK;
}
D6Status mapTable(uint32_t bytes,void* out) {
    if(!out)return D6_INVALID;
    if(bytes!=sizeof(D6PHostV2))return D6_BUFFER_SIZE;
    const D6PHostV2 table={D6P_ABI_V2,bytes,sizeof(D6PTraceV2),sizeof(btScalar),mappedStep};
    std::memcpy(out,&table,sizeof table);return D6_OK;
}
D6Status zTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6ZHostV2))return D6_BUFFER_SIZE;
    const D6ZHostV2 v{D6Z_ABI_V2,n,sizeof(btScalar),sizeof(D6ZInfoV2),spatialStep,spatialRead};
    std::memcpy(out,&v,n);return D6_OK;
}
D6Status vTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6VHostV2))return D6_BUFFER_SIZE;
    const D6VHostV2 v{D6V_ABI_V2,n,sizeof(btScalar),sizeof(D6VTraceV2),continuousStep,continuousRead};
    std::memcpy(out,&v,n);return D6_OK;
}
D6Status hTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6HHostV2))return D6_BUFFER_SIZE;
    const D6HHostV2 v{D6H_ABI_V2,n,sizeof(btScalar),sizeof(D6HTraceV2),preciseStep,preciseRead};
    std::memcpy(out,&v,n);return D6_OK;
}
D6Status wTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6WHostV2))return D6_BUFFER_SIZE;
    const D6WHostV2 v{D6W_ABI_V2,n,sizeof(btScalar),sizeof(D6WTraceV2),sizeof(D6WReplayV2),
                      configureWide,readWide,replayWide};
    std::memcpy(out,&v,n);return D6_OK;
}
D6Status jTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6JHostV2))return D6_BUFFER_SIZE;
    const D6JHostV2 v{D6J_ABI_V2,n,sizeof(btScalar),sizeof(D6JInputV2),sizeof(D6JResultV2),
      sizeof(D6JSampleV2),sizeof(D6JInfoV2),D6J_MAX_TRACE,jCreate,jInfo,jEvaluate,jCapture,jRead};
    std::memcpy(out,&v,n);return D6_OK;
}
D6Status effectiveTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6EHostV2))return D6_BUFFER_SIZE;
    const D6EHostV2 v{D6E_ABI_V2,n,sizeof(btScalar),sizeof(D6EInputV2),sizeof(D6EResultV2),
        sizeof(D6EInfoV2),effectiveCreate,effectiveInfo,effectiveEvaluate};
    std::memcpy(out,&v,n);return D6_OK;
}
D6Status numericTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6NHostV2))return D6_BUFFER_SIZE;
    const D6NHostV2 t{D6N_ABI_V2,n,sizeof(btScalar),sizeof(D6NJointV2),sizeof(D6NBatchV2),
        sizeof(D6NStateV2),numericContract,numericProject,numericEncode,numericDecode,numericWiden,numericInspect};
    std::memcpy(out,&t,n);return D6_OK;
}
D6Status hostTable(uint32_t bytes,void* out) {
    if(!out) return D6_INVALID;
    if(bytes!=sizeof(D6XHostV2)) return D6_BUFFER_SIZE;
    const D6XHostV2 table={D6X_ABI_V2,sizeof(D6XHostV2),sizeof(btScalar),sizeof(D6XJointV2),
        sizeof(D6XJointInfoV2),sizeof(D6XStepV2),D6PREP_MAX_ROWS,0,
        create,destroy,get,update,reroute,rebind,control,thresholds,step,info,frame,rows,plan,impulses};
    std::memcpy(out,&table,sizeof(table));
    return D6_OK;
}
}
}

extern "C" uint32_t d6g_tgs_history_version(void){return btTwo::tgsHistoryVersion();}

extern "C" uint32_t d6f_contact_version(void){return btTwo::contactVersion();}
