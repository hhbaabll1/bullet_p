#include "state.hpp"
#include <algorithm>

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
namespace {
bool dynamic(const btRigidBody* b) { return b && !b->isStaticOrKinematicObject(); }
bool movable(const btRigidBody* b) { return b && (!b->isStaticObject() || b->isKinematicObject()); }
}
bool Joint::State::sleeping() const {
    bool any=false;
    for (int i=0;i<2;++i) {
        if (trees[i]) {
            any=true;
            if (!trees[i]->isSleeping()) return false;
            continue;
        }
        const auto& e=ends[i];
        if (!dynamic(e.body)) continue;
        any=true;
        if (e.body->getActivationState()!=ISLAND_SLEEPING ||
            !e.body->getTotalForce().isZero() || !e.body->getTotalTorque().isZero()) return false;
        const auto* pending=life().getForceState(*e.body);
        if (pending && pending->loaded()) return false;
    }
    return any;
}
void Joint::State::wakeActors() {
    for (int i=0;i<2;++i) {
        if (trees[i]) {
            if ((!i || trees[0]!=trees[1]) && trees[i]->getRuntime().enabled())
                multi->wakeUpArticulation(*trees[i]);
            continue;
        }
        auto& e=ends[i];
        if (!dynamic(e.body)) continue;
        if (!e.body->wakeUpPhysX()) e.body->activate(true);
    }
}
void Joint::State::record(btScalar dt) {
    ++diag.completed;
    if (!limit) return;
    ImpulseSample sample;
    sample.sequence=diag.completed;
    sample.revision=diag.revision;
    sample.backend=backend();
    sample.dt=dt;
    sample.broken=owner()->isBroken();
    auto f=btPhysXTgsFeedback();
    if (batch.count) f=owner()->getPhysXTgsFeedback();
    sample.forceA=f.m_forceA; sample.forceB=f.m_forceB;
    sample.torqueA=f.m_torqueA; sample.torqueB=f.m_torqueB;
    sample.linearImpulseA=f.m_forceA*dt; sample.linearImpulseB=f.m_forceB*dt;
    sample.angularImpulseA=f.m_torqueA*dt; sample.angularImpulseB=f.m_torqueB*dt;
    sample.hostLinearImpulse=f.m_linearImpulse;
    sample.hostAngularImpulse=f.m_angularImpulse;
    if (samples.size()<limit) samples.push_back(sample);
    else { samples[head]=sample; head=(head+1)%limit; }
}
void Joint::State::ordered(std::vector<ImpulseSample>& out) const {
    out.assign(samples.begin()+head,samples.end());
    out.insert(out.end(),samples.begin(),samples.begin()+head);
}
D6Status Joint::setHistoryCapacity(unsigned n) {
    if (!alive()) return D6_NO_JOINT;
    auto& s=*state_;
    if (s.life().busy()) return D6_BUSY;
    if (!s.manager && !s.trackedTree && n) return D6_UNSUPPORTED;
    if (n>65536) return D6_CAPACITY;
    if (n==s.limit) return D6_OK;
    std::vector<ImpulseSample> replacement;
    replacement.reserve(n);
    const size_t first=s.samples.size()-std::min<size_t>(n,s.samples.size());
    for (size_t i=first;i<s.samples.size();++i) replacement.push_back(s.samples[(s.head+i)%s.samples.size()]);
    s.samples.swap(replacement);
    s.limit=n;
    s.head=0;
    return D6_OK;
}
D6Status Joint::history(std::vector<ImpulseSample>& out) const {
    if (!alive()) return D6_NO_JOINT;
    if (state_->life().busy()) return D6_BUSY;
    if (!state_->manager && !state_->trackedTree) return D6_UNSUPPORTED;
    state_->ordered(out);
    return D6_OK;
}
D6Status Joint::setBreakForce(btScalar force,btScalar torque) {
    if (!alive()) return D6_NO_JOINT;
    auto& s=*state_;
    if (s.life().busy()) return D6_BUSY;
    // Extended feedback tests the solver-space angular impulse on side A.
    // A world/static endpoint there has zero angular Jacobian. Never accept
    // a physical torque threshold which the backend cannot enforce.
    if (s.linked() && !s.trees[0] && !dynamic(s.ends[0].body) &&
        torque>=0 && torque<BT_LARGE_FLOAT) return D6_UNSUPPORTED;
    auto common=s.owner()->getCommonParameters();
    common.m_breakForce=force;
    common.m_breakTorque=torque;
    if (!s.owner()->setCommonParameters(common).isOk()) return D6_INVALID;
    s.changed(false);
    return D6_OK;
}
D6Status Joint::setEnabled(bool enabled) {
    if (!alive()) return D6_NO_JOINT;
    auto& s=*state_;
    if (s.life().busy()) return D6_BUSY;
    if (s.owner()->isEnabled()==enabled) return D6_OK;
    s.owner()->setEnabled(enabled);
    s.changed(false);
    if (enabled) s.wakeActors();
    return D6_OK;
}
D6Status Joint::repair() {
    if (!alive()) return D6_NO_JOINT;
    auto& s=*state_;
    if (s.life().busy()) return D6_BUSY;
    if (!s.owner()->isBroken()) return D6_OK;
    if (s.native) {
        if (!s.native->repair().isOk()) return D6_HOST_REJECTED;
    } else {
        s.typed->repair();
        // A restored broken joint did not break in this world's event
        // queue. The normal host repair path cannot recover its two refs.
        if (s.repairRefs) {
            s.typed->getRigidBodyA().addConstraintRef(s.typed.get());
            s.typed->getRigidBodyB().addConstraintRef(s.typed.get());
            s.repairRefs=false;
        }
    }
    s.changed(false);
    s.wakeActors();
    return D6_OK;
}
D6Status Joint::sleep() {
    if (!alive()) return D6_NO_JOINT;
    auto& s=*state_;
    if (s.life().busy()) return D6_BUSY;
    for (auto* tree:s.trees) if (tree && !tree->getRuntime().enabled()) return D6_UNSUPPORTED;
    bool any=false;
    for (const auto& e:s.ends) if (dynamic(e.body)) {
        if (e.body->isPhysXSimulationDisabled() || e.body->getActivationState()==DISABLE_SIMULATION)
            return D6_HOST_REJECTED;
        any=true;
    }
    if (!any) return D6_UNSUPPORTED;
    for (int i=0;i<2;++i) {
        if (s.trees[i]) {
            if ((!i || s.trees[0]!=s.trees[1]) &&
                !s.multi->putArticulationToSleep(*s.trees[i]).isOk()) return D6_HOST_REJECTED;
            continue;
        }
        auto& e=s.ends[i];
        if (!dynamic(e.body)) continue;
        auto& b=*e.body;
        if (!b.putToSleepPhysX()) {
            auto& life=s.life();
            const auto* pending=life.getForceState(b);
            for (auto mode:{btPhysXForceMode::eFORCE,btPhysXForceMode::eIMPULSE}) {
                if (!pending || (mode==btPhysXForceMode::eFORCE ?
                    pending->m_linear.isZero() && pending->m_angular.isZero() :
                    pending->m_linearStep.isZero() && pending->m_angularStep.isZero())) continue;
                life.clearForce(b,mode);
                life.clearTorque(b,mode);
            }
            b.clearForces();
            const btVector3 zero(0,0,0);
            b.setLinearVelocity(zero); b.setAngularVelocity(zero);
            b.setInterpolationLinearVelocity(zero); b.setInterpolationAngularVelocity(zero);
            b.setInterpolationWorldTransform(b.getCenterOfMassTransform());
            b.forceActivationState(ISLAND_SLEEPING);
        }
    }
    s.changed(false);
    return D6_OK;
}
D6Status Joint::wake() {
    if (!alive()) return D6_NO_JOINT;
    auto& s=*state_;
    if (s.life().busy()) return D6_BUSY;
    for (const auto& e:s.ends) if (dynamic(e.body) &&
        (e.body->isPhysXSimulationDisabled() || e.body->getActivationState()==DISABLE_SIMULATION)) return D6_HOST_REJECTED;
    s.wakeActors();
    s.changed(false);
    return D6_OK;
}
D6Status Joint::rebind(Endpoint a,Endpoint b) {
    if (!alive()) return D6_NO_JOINT;
    auto& s=*state_;
    auto& life=s.life();
    if (life.busy()) return D6_BUSY;
    if (s.linked()) return D6_UNSUPPORTED;
    if (a.body==b.body || !(movable(a.body) || movable(b.body))) return D6_INVALID;
    for (const auto* body:{a.body,b.body})
        if (body && !detail::member(s.scene(),*body)) return D6_INVALID;
    const Endpoint old[]={s.ends[0],s.ends[1]};
    Parameters staged=s.config;
    // Rebinding carries over local coordinates, including the numeric
    // placement of a former world end. An explicit world placement can
    // subsequently be submitted via update().
    for (int i=0;i<2;++i) if (!old[i].body && (i?b.body:a.body)) staged.space[i]=FrameSpace::Actor;
    s.ends[0]=a; s.ends[1]=b;
    bool reset;
    State::Candidate candidate;
    const auto rc=s.stage(staged,s.backend(),reset,candidate);
    s.ends[0]=old[0]; s.ends[1]=old[1];
    if (rc!=D6_OK) return rc;
    // The host validates all live Gear/Rack references and collision refs
    // before changing anything. Keep the same D6 object and registration.
    if (!life.setActors(*s.owner(),a.body,b.body).isOk()) return D6_HOST_REJECTED;
    s.ends[0]=a; s.ends[1]=b;
    for (int i=0;i<2;++i) {
        const auto& off=s.ends[i].actorInCom;
        const btTransform tr(quat(off.q),vec(off.p));
        if (!s.owner()->setActorToCom(i,tr).isOk()) return D6_HOST_REJECTED;
    }
    if (s.typed && !s.setReferenceFrames(staged)) return D6_HOST_REJECTED;
    s.config=staged;
    s.pairValid=false;
    s.changed(true,&candidate);
    s.wakeActors();
    return D6_OK;
}
}
}
