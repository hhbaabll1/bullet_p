#include "state.hpp"
#include "d6adapter/checkpoint.hpp"
#include "graph.hpp"
#include <algorithm>
#include <map>
#include <set>

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
namespace detail {
struct RestoreGroup {
    World* world=nullptr;
    std::map<uint64_t,std::unique_ptr<Joint>> joints;
    std::vector<std::unique_ptr<btPhysXCouplingConstraint>> links;
    // Release references before any coordinate object. Also handle an
    // application that already detached a link or removed an endpoint.
    void detach() {
        for (auto& c:links) {
            for (int i=0;i<world->getNumConstraints();i++) if (world->getConstraint(i)==c.get()) {
                world->removeConstraint(c.get());
                break;
            }
        }
        links.clear();
        for (auto& j:joints) if (auto* c=j.second->coordinate()) world->removeConstraint(c);
        joints.clear();
        world=nullptr;
    }
};
}
void World::dropRestored(bool shutdown) {
    if (restored_ && (shutdown || restored_.unique())) {
        restored_->detach();
        restored_.reset();
    }
}
Checkpoint::~Checkpoint() { clear(); }
D6Status Checkpoint::clear() noexcept {
    if (!group_) return D6_OK;
    World* w=group_->world;
    if (w && w->getConstraintLifecycle().busy()) return D6_BUSY;
    group_.reset();
    if (w) w->dropRestored(false);
    return D6_OK;
}
Joint* Checkpoint::find(uint64_t id) const noexcept {
    if (!group_) return nullptr;
    auto it=group_->joints.find(id);
    return it!=group_->joints.end() && it->second->alive()?it->second.get():nullptr;
}
btPhysXCouplingConstraint* Checkpoint::coupling(size_t i) const noexcept {
    return i<couplingCount()?group_->links[i].get():nullptr;
}
size_t Checkpoint::size() const noexcept { return group_?group_->joints.size():0; }
size_t Checkpoint::couplingCount() const noexcept { return group_?group_->links.size():0; }

namespace {
using namespace detail;
using ActorMap=std::map<uint64_t,btRigidBody*>;
using IdMap=std::map<const btRigidBody*,uint64_t>;
bool bindActors(World& w,const std::vector<BodyBinding>& list,ActorMap& bodies,IdMap& ids) {
    if (list.empty() || list.size()>65536) return false;
    ids[&btTypedConstraint::getFixedBody()]=0;
    bodies[0]=nullptr;
    for (auto& b:list) {
        if (!b.id || !b.body || !member(w,*b.body) || !bodies.emplace(b.id,b.body).second ||
            !ids.emplace(b.body,b.id).second) return false;
    }
    return true;
}
bool isCoupling(const btTypedConstraint& c) {
    return c.getConstraintType()==PHYSX_GEAR_CONSTRAINT_TYPE ||
           c.getConstraintType()==PHYSX_RACK_AND_PINION_CONSTRAINT_TYPE;
}
btConstraintObjectRef bodyRef(uint64_t id) {
    return btConstraintObjectRef(id,id?BT_CONSTRAINT_RIGID_BODY:BT_CONSTRAINT_WORLD);
}
bool suppressed(btTypedConstraint* joint) {
    auto& b=joint->getRigidBodyA();
    for (int i=0;i<b.getNumConstraintRefs();++i) if (b.getConstraintRef(i)==joint) return true;
    return false;
}
void unsuppress(btTypedConstraint* joint) {
    if (suppressed(joint)) {
        joint->getRigidBodyA().removeConstraintRef(joint);
        joint->getRigidBodyB().removeConstraintRef(joint);
    }
}
}

D6Status Checkpoint::save(const char* path,World& w,const std::vector<BodyBinding>& bindings) try {
    if (w.stepping_ || w.getConstraintLifecycle().busy()) return D6_BUSY;
    if (!w.getTgsStatus().isOk() || w.lastStatus()!=D6_OK) return D6_HOST_REJECTED;
    Graph data;
    ActorMap bodies;
    IdMap ids;
    if (!bindActors(w,bindings,bodies,ids)) return D6_INVALID;
    data.actors.reserve(bindings.size());
    for (const auto& binding:bindings) {
        data.actors.emplace_back();
        auto& a=data.actors.back();
        a.id=binding.id;
        if (!a.capture(w,*binding.body)) return D6_UNSUPPORTED;
    }
    data.remainder=w.m_localTime;
    data.fixedStep=w.m_fixedTimeStep;
    std::map<const btTypedConstraint*,uint32_t> slots;
    for (int i=0;i<w.getNumConstraints();++i) slots[w.getConstraint(i)]=uint32_t(i);
    std::map<const btTypedConstraint*,uint64_t> coordinates;
    for (auto& h:w.handles_) {
        auto& s=*h;
        if (!s.ready() || !s.attached() || s.retired || !slots.count(s.owner())) return D6_HOST_REJECTED;
        if (s.typed) coordinates[s.typed.get()]=s.diag.id;
        data.joints.emplace_back();
        auto& j=data.joints.back();
        j.id=s.diag.id; j.slot=slots.at(s.owner());
        for (int k=0;k<2;++k) {
            if (s.ends[k].body) {
                if (!ids.count(s.ends[k].body)) return D6_INVALID;
                j.actor[k]=ids.at(s.ends[k].body);
            }
            j.offset[k]=s.ends[k].actorInCom;
        }
        j.p=s.config;
        j.typed=bool(s.typed); j.route=s.backend();
        j.enabled=s.owner()->isEnabled(); j.broken=s.owner()->isBroken();
        j.hasCover=s.hasCover;
        if (j.hasCover) j.cover=s.cover;
        j.force=s.owner()->getCommonParameters().m_breakForce;
        j.torque=s.owner()->getCommonParameters().m_breakTorque;
        j.revision=s.diag.revision; j.calls=s.diag.prepareCalls; j.completed=s.diag.completed;
        j.capacity=s.limit;
        s.ordered(j.history);
    }
    for (int i=0;i<w.getNumConstraints();++i) {
        btTypedConstraint* base=w.getConstraint(i);
        if (!isCoupling(*base)) continue;
        auto& c=*static_cast<btPhysXCouplingConstraint*>(base);
        auto* a=c.getReference(0);
        auto* b=c.getReference(1);
        if (!coordinates.count(a) && !coordinates.count(b)) continue;
        // Never serialize a process pointer, an unbound half-link, or a
        // borrowed coordinate whose owner is outside this checkpoint.
        if (!coordinates.count(a) || !coordinates.count(b) || a==b) return D6_UNSUPPORTED;
        data.links.emplace_back();
        auto& l=data.links.back();
        l.slot=uint32_t(i);
        l.rack=c.getConstraintType()==PHYSX_RACK_AND_PINION_CONSTRAINT_TYPE;
        l.enabled=c.isEnabled(); l.suppress=suppressed(&c);
        l.route=w.getConstraintBackend(&c)==BT_CONSTRAINT_BACKEND_BULLET?Backend::PGS:Backend::TGS;
        for (int k=0;k<2;++k) {
            const auto* body=k?&c.getRigidBodyB():&c.getRigidBodyA();
            if (!ids.count(body)) return D6_INVALID;
            l.actor[k]=ids.at(body);
            l.ref[k]=coordinates.at(c.getReference(k));
            l.offset[k]=c.getActorToCom(k);
        }
        btConstraintDescription desc;
        uint64_t label=1;
        while (label==l.ref[0] || label==l.ref[1]) ++label;
        if (!c.writeDescription(label,bodyRef(l.actor[0]),bodyRef(l.actor[1]),desc).isOk() ||
            desc.m_constraintReferences.size()!=2 || desc.m_constraintReferences[0]!=l.ref[0] ||
            desc.m_constraintReferences[1]!=l.ref[1] || !c.saveCouplingPhase(l.phase).isOk()) return D6_INVALID;
        l.frame[0]=desc.m_frameA; l.frame[1]=desc.m_frameB;
        l.common=desc.m_common;
    }
    data.hostSlots=uint32_t(w.getNumConstraints()-data.joints.size()-data.links.size());
    Wire file;
    if (!data.process(file)) return D6_INVALID;
    return file.save(path)?D6_OK:D6_OPEN_FAILED;
} catch (...) { return D6_INTERNAL; }
D6Status Checkpoint::restore(const char* path,const Session& session,World& w,
                             const std::vector<BodyBinding>& bindings) try {
    if (group_ || w.restored_ || w.stepping_ || w.getConstraintLifecycle().busy()) return D6_BUSY;
    if (!session.ready()) return D6_NOT_LOADED;
    Wire file;
    if (!file.load(path)) return D6_OPEN_FAILED;
    Graph data;
    if (!data.process(file) || data.hostSlots!=unsigned(w.getNumConstraints())) return D6_INVALID;
    ActorMap bodies;
    IdMap ids;
    if (!bindActors(w,bindings,bodies,ids) || bindings.size()!=data.actors.size()) return D6_INVALID;
    std::vector<ActorState> previous(data.actors.size());
    for (size_t i=0;i<data.actors.size();++i) {
        const auto& actor=data.actors[i];
        if (!bodies.count(actor.id)) return D6_INVALID;
        auto& b=*bodies.at(actor.id);
        previous[i].id=actor.id;
        if (!actor.matches(w,b) || !previous[i].capture(w,b)) return D6_INVALID;
    }
    for (const auto& j:data.joints) {
        if (w.containsId(j.id) || w.getConstraintLifecycle().find(j.id)) return D6_DUPLICATE_ID;
        if (detail::header(j.p)!=D6_OK) return D6_INVALID;
    }
    std::vector<btTypedConstraint*> order(data.hostSlots+data.joints.size()+data.links.size());
    auto group=std::make_shared<RestoreGroup>();
    group->world=&w;
    group->links.reserve(data.links.size());
    // Keep a rollback image until the last phase header and actor check pass.
    // Every new constraint is appended after the application's own objects.
    struct Rollback {
        RestoreGroup& group;
        ActorMap& bodies;
        std::vector<ActorState>& before;
        bool commit=false;
        Rollback(RestoreGroup& g,ActorMap& b,std::vector<ActorState>& s):group(g),bodies(b),before(s) {}
        ~Rollback() {
            if (commit) return;
            auto& world=*group.world;
            group.detach();
            for (auto& state:before) state.apply(world,*bodies.at(state.id));
        }
    } rollback(*group,bodies,previous);
    for (const auto& a:data.actors) if (!a.apply(w,*bodies.at(a.id))) return D6_HOST_REJECTED;
    for (const auto& j:data.joints) {
        auto& entry=group->joints[j.id];
        entry.reset(new Joint);
        auto& joint=*entry;
        const Endpoint a(bodies.at(j.actor[0]),j.offset[0]),b(bodies.at(j.actor[1]),j.offset[1]);
        const auto status=joint.createImpl(session,w,j.id,a,b,j.p,j.route,j.typed);
        if (status!=D6_OK) return status;
        auto& state=*joint.state_;
        auto* owner=state.owner();
        order[j.slot]=owner;
        if (joint.setBreakForce(j.force,j.torque)!=D6_OK || joint.setEnabled(j.enabled)!=D6_OK ||
            joint.setHistoryCapacity(j.capacity)!=D6_OK) return D6_HOST_REJECTED;
        state.samples.assign(j.history.begin(),j.history.end());
        state.cover=j.cover;
        state.hasCover=j.hasCover;
        state.diag.completed=j.completed;
        state.diag.prepareCalls=j.calls;
        state.diag.revision=j.revision;
        if (j.broken) {
            // Restore the latch without firing a second break notification.
            btPhysXTgsFeedback broken;
            broken.m_broken=true;
            owner->onPhysXTgsFeedback(broken);
            if (state.native) {
                if (!state.native->setFlags(state.native->getFlags()).isOk()) return D6_HOST_REJECTED;
            } else {
                unsuppress(owner);
                state.repairRefs=true;
            }
        }
    }
    for (auto& l:data.links) {
        auto& a=l.actor[0]?*bodies.at(l.actor[0]):btTypedConstraint::getFixedBody();
        auto& b=l.actor[1]?*bodies.at(l.actor[1]):btTypedConstraint::getFixedBody();
        auto* left=group->joints.at(l.ref[0])->coordinate();
        auto* right=group->joints.at(l.ref[1])->coordinate();
        const auto& fa=l.frame[0].m_transform;
        const auto& fb=l.frame[1].m_transform;
        std::unique_ptr<btPhysXCouplingConstraint> link;
        if (l.rack) {
            auto* rack=new btPhysXRackAndPinionConstraint(a,b,fa,fb);
            link.reset(rack);
            if (!rack->setJoints(left,right,l.ref[0],l.ref[1]).isOk()) return D6_INVALID;
        } else {
            auto* gear=new btPhysXGearConstraint(a,b,fa,fb);
            link.reset(gear);
            if (!gear->setHinges(left,right,l.ref[0],l.ref[1]).isOk()) return D6_INVALID;
        }
        if (!link->setFrames(l.frame[0],l.frame[1]).isOk() ||
            !link->setActorToCom(0,l.offset[0]).isOk() || !link->setActorToCom(1,l.offset[1]).isOk() ||
            !link->setCommonParameters(l.common).isOk() || !link->restoreCouplingPhase(l.phase).isOk())
            return D6_INVALID;
        link->setEnabled(l.enabled);
        order[l.slot]=link.get();
        group->links.push_back(std::move(link));
        auto* raw=group->links.back().get();
        const int n=w.getNumConstraints();
        w.addConstraint(raw,l.suppress);
        if (w.getNumConstraints()!=n+1 || !w.setConstraintBackend(raw,host(l.route)).isOk())
            return D6_HOST_REJECTED;
    }
    // Registration can wake the endpoints. Apply the saved motion and sleep
    // filters last, preserving the order of the application's other joints.
    for (const auto& a:data.actors) if (!a.apply(w,*bodies.at(a.id))) return D6_HOST_REJECTED;
    size_t next=0;
    for (auto& c:order) if (!c) c=w.getConstraint(int(next++));
    for (size_t i=0;i<order.size();++i) w.m_constraints[int(i)]=order[i];
    w.m_localTime=data.remainder;
    w.m_fixedTimeStep=data.fixedStep;
    w.restored_=group;
    group_=group;
    rollback.commit=true;
    return D6_OK;
} catch (...) { return D6_INTERNAL; }
}
}
