// Static, precision-specific bridge. The provider sees only V1 value types.
#include "internal.hpp"
#include <d6x/host.hpp>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <mutex>
#include <thread>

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
    Lease lease;  // Joint dies and drops its V1 session before this lease is returned.
    d6::Joint joint;
    H bodies[2]={};
    D6Pose offsets[2]={};
    void remember(const D6XJointV2& p) {
        for(int k=0;k<2;++k) { bodies[k]=p.bodies[k]; offsets[k]=p.actor_in_com[k]; }
    }
};
struct Context {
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
D6Status create(H session,H wid,const D6XJointV2* desc,uint32_t bytes,H* out) {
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
        if(auto rc=entry.joint.createReferenced(s,c.world,desc->id,ends[0],ends[1],p,route(desc->backend))) return rc;
        entry.remember(*desc);
        pending.id=0;
        *out=id;
        return D6_OK;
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
                d.frame_space[k]=uint32_t(p.space[k]); d.bodies[k]=e.bodies[k]; d.actor_in_com[k]=e.offsets[k];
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
            if(std::memcmp(e.bodies,d->bodies,sizeof(e.bodies)) ||
               std::memcmp(e.offsets,d->actor_in_com,sizeof(e.offsets))) return D6_INVALID;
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
bool fits(double value) {
    return std::isfinite(value) && value>=0 && value<=std::numeric_limits<btScalar>::max() &&
           (!value || btScalar(value)!=0);
}
D6Status thresholds(H w,H j,double f,double t) {
    if(!fits(f) || !fits(t)) return D6X_RANGE;
    return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.setBreakForce(btScalar(f),btScalar(t));});
}
D6Status step(H w,const D6XStepV2* p,uint32_t n) {
    if(auto rc=check(p,n)) return rc;
    const auto request=*p;
    if(!fits(request.dt) || !request.dt || !request.substeps || request.substeps>D6X_MAX_SUBSTEPS) return D6X_RANGE;
    const btScalar dt=btScalar(request.dt);
    // A double host still needs a positive representable float time for PhysX.
    if(request.dt>std::numeric_limits<float>::max() || !std::isnormal(float(dt))) return D6X_RANGE;
    return visit(w,[&](Context& c)->D6Status {
        for(uint32_t i=0;i<request.substeps;++i) {
            if(c.world.stepSimulation(dt,1,dt)!=1) {
                if(auto rc=c.world.lastStatus()) return rc;
                return d6::D6_HOST_REJECTED;
            }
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
} // private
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
void World::removeConstraint(btTypedConstraint* p) {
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
