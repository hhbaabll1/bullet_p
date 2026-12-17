#include "state.hpp"
#include <BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h>
#include <algorithm>
#include <BulletDynamics/ConstraintSolver/btSolverConstraint.h>
#include <BulletDynamics/ConstraintSolver/btSolverBody.h>

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif

namespace {
btRigidBody& body(const Endpoint& end) {
    return end.body?*end.body:btTypedConstraint::getFixedBody();
}
btTransform transform(D6Pose p) { return btTransform(quat(p.q),vec(p.p)); }

D6Status addRouted(btPhysXTgsDynamicsWorld& w,btTypedConstraint& joint,
                   bool disableCollision,btConstraintSolverBackend backend) {
    if (w.getConstraintLifecycle().busy()) return D6_BUSY;
    // The pinned host has two disjoint type ranges. Managed custom joints
    // belong to the host lifecycle and never enter the caller-owned path.
    const auto kind=joint.getConstraintType();
    const bool native=kind>=POINT2POINT_CONSTRAINT_TYPE && kind<=D6_SPRING_2_CONSTRAINT_TYPE;
    const bool migrated=kind>=DISTANCE_CONSTRAINT_TYPE && kind<=PHYSX_RACK_AND_PINION_CONSTRAINT_TYPE;
    if (backend==BT_CONSTRAINT_BACKEND_BULLET ? !native : !migrated) return D6_UNSUPPORTED;
    for (int i=0;i<w.getNumConstraints();++i)
        if (w.getConstraint(i)==&joint) return D6_BUSY;
    const auto& a=joint.getRigidBodyA();
    const auto& b=joint.getRigidBodyB();
    if (&a==&b) return D6_INVALID;
    for (const auto* body:{&a,&b})
        if (body!=&btTypedConstraint::getFixedBody() && !detail::member(w,*body)) return D6_INVALID;

    // The host only accepts a per-joint selection after registration.
    const int before=w.getNumConstraints();
    w.addConstraint(&joint,disableCollision);
    if (w.getNumConstraints()!=before+1) return D6_HOST_REJECTED;
    if (!w.setConstraintBackend(&joint,backend).isOk() ||
        w.getConstraintBackend(&joint)!=backend) {
        w.removeConstraint(&joint);
        return D6_HOST_REJECTED;
    }
    return D6_OK;
}

}

D6Status addBulletPGS(btPhysXTgsDynamicsWorld& w,btTypedConstraint& joint,bool disableCollision) {
    return addRouted(w,joint,disableCollision,BT_CONSTRAINT_BACKEND_BULLET);
}

D6Status addPhysXTGS(btPhysXTgsDynamicsWorld& w,btTypedConstraint& joint,bool disableCollision) {
    return addRouted(w,joint,disableCollision,BT_CONSTRAINT_BACKEND_PHYSX_TGS);
}

// A true host D6 is required: Gear and Rack dispatch by type then read
// nonvirtual D6 coordinates from the base frames. All rows are external.
struct Joint::State::Reference final : btPhysXD6Constraint {
    State& s;
    explicit Reference(State& state)
        :btPhysXD6Constraint(body(state.ends[0]),body(state.ends[1]),
                             btTransform::getIdentity(),btTransform::getIdentity()),s(state) {}

    bool configure(const Parameters& p) {
        btConstraintLocalFrame frames[2];
        for (int i=0;i<2;++i) {
            auto& f=frames[i];
            f.m_space=p.space[i]==FrameSpace::World?BT_CONSTRAINT_WORLD_FRAME:
                      p.space[i]==FrameSpace::Actor?BT_CONSTRAINT_ACTOR_FRAME:BT_CONSTRAINT_COM_FRAME;
            f.m_transform=transform(p.desc.frame[i]);
            if (!validFrame(f)) return false;
        }
        return setFrames(frames[0],frames[1]).isOk();
    }
    void onPhysXOriginShift(const btVector3& shift) override {
        btPhysXOrdinaryRigidJoint::onPhysXOriginShift(shift);
        s.onOriginShift(shift);
    }
    bool bindPhysXTgsLinkFrame(int i,const btTransform& frame) override {
        if (!setActorToCom(i,frame).isOk()) return false;
        s.onComShift(unsigned(i));
        return true;
    }

    D6Status build(btPhysXTgsJointRows& out,bool simulation) {
        out.m_owner=this;
        out.m_rows.resize(0);
        out.m_breakForce=m_common.m_breakForce;
        out.m_breakTorque=m_common.m_breakTorque;
        if (!isEnabled() || !m_common.m_enabled || isPhysXBroken() || s.retired) return D6_OK;
        btPhysX1DConstraint rows[D6PREP_MAX_ROWS];
        btPhysXConstraintInvMassScale mass;
        unsigned n=0;
        if (simulation) {
            n=s.emit(rows,out.m_body0WorldOffset,D6PREP_MAX_ROWS,mass,
                     s.config.desc.extended_limits!=0,out.m_anchorA,out.m_anchorB);
            if (n>D6PREP_MAX_ROWS) return s.diag.lastStatus;
        } else {
            D6InputV1 x;
            D6BatchV1 batch;
            btQuaternion q;
            auto rc=s.inputFor(s.config,true,x,q);
            if (rc!=D6_OK) return rc;
            rc=s.build(x,rows,D6PREP_MAX_ROWS,mass,out.m_body0WorldOffset,
                       out.m_anchorA,out.m_anchorB,batch,s.backend(),false,n);
            if (rc!=D6_OK) return rc;

        }
        detail::publicRows(out,rows,n,mass,s.config.desc.limits_are_forces!=0);
        return D6_OK;
    }

    // Only a typed extension can replace an SI row suppressed by the host
    // response threshold. Leave ordinary rows entirely to the base adapter.
    bool finalizeExtensionRow(btSolverConstraint& row,int i,const btContactSolverInfo& info,
                              const btSolverBody& a,const btSolverBody& b) override {
        if (!btPhysXOrdinaryRigidJoint::finalizeExtensionRow(row,i,info,a,b)) return false;
        if (!s.advanced || !s.advanced->valid || !s.latched || i<0 ||
            unsigned(i)>=s.advanced->plan.active.count ||
            s.advanced->plan.classification[i]!=D6_RESPONSE_TINY) return true;
        const auto& p=s.advanced->plan;
        const auto& v=p.active.rows[i];
        const auto response=row.m_contactNormal1.dot(row.m_contactNormal1*a.internalGetInvMass()*
                                    (1+row.m_linearResponseOffsetA))+
            row.m_contactNormal2.dot(row.m_contactNormal2*b.internalGetInvMass()*
                                    (1+row.m_linearResponseOffsetB))+
            row.m_relpos1CrossNormal.dot(row.m_angularComponentA)+
            row.m_relpos2CrossNormal.dot(row.m_angularComponentB);
        const auto speed=row.m_contactNormal1.dot(getRigidBodyA().getLinearVelocity()+a.m_externalForceImpulse)+
            row.m_contactNormal2.dot(getRigidBodyB().getLinearVelocity()+b.m_externalForceImpulse)+
            row.m_relpos1CrossNormal.dot(getRigidBodyA().getAngularVelocity()+a.m_externalTorqueImpulse)+
            row.m_relpos2CrossNormal.dot(getRigidBodyB().getAngularVelocity()+b.m_externalTorqueImpulse);
        D6CoefficientsV1 c;
        const float r=detail::narrow(response);
        if (!(r>getPhysXTgsSettings().m_minResponseThreshold) || !std::isnormal(r) ||
            !std::isfinite(1.f/r) || s.session.policy()->coefficients(&v,detail::narrow(info.m_timeStep),
                r,detail::narrow(speed),s.config.desc.allow_small_spring,&c)!=D6_OK) {
            row.m_lowerLimit=row.m_upperLimit=row.m_rhs=row.m_jacDiagABInv=0;
            s.diag.lastStatus=D6_HOST_REJECTED;
            return true;
        }
        const btScalar scale=(p.limits_are_forces && (v.flags&D6_DRIVE_LIMIT))?info.m_timeStep:btScalar(1);
        row.m_lowerLimit=btMax(-getBreakingImpulseThreshold(),btScalar(v.min_impulse)*scale);
        row.m_upperLimit=btMin(getBreakingImpulseThreshold(),btScalar(v.max_impulse)*scale);
        row.m_rhs=c.constant;
        row.m_jacDiagABInv=c.inverse_diagonal;
        row.m_cfm=c.cfm;
        return true;
    }
    void onExtensionRowSolved(int index,btScalar impulse,btScalar dt) override {
        btPhysXOrdinaryRigidJoint::onExtensionRowSolved(index,impulse,dt);
        if (s.advanced && s.latched && dt==s.duration && s.preparedRoute==Backend::PGS &&
            index>=0 && unsigned(index)<s.advanced->plan.active.count && !s.advanced->ordinarySI) {
            s.advanced->totals[index]=detail::narrow(impulse);
            s.advanced->mask|=1u<<index;
        }
    }
    // Mirror the pinned ordinary joint reset, preserving the aligned array
    // in the adapter-owned D6 subtype. All other state remains per-step.
    void flush() {
        m_prepared.m_rows.resize(0);
        m_linearImpulse.setZero();
        m_angularImpulse.setZero();
        m_feedback.m_appliedForceBodyA.setZero();
        m_feedback.m_appliedForceBodyB.setZero();
        m_feedback.m_appliedTorqueBodyA.setZero();
        m_feedback.m_appliedTorqueBodyB.setZero();
        m_status=btConstraintStatus();
    }
    D6Status latch() {
        flush();
        const auto rc=build(m_prepared,true);
        if (rc!=D6_OK) {
            m_status=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"external D6 preparation failed");
            return rc;
        }
        onPhysXTgsFeedback(btPhysXTgsFeedback());
        s.latched=true;
        return D6_OK;
    }
    void prepareRows() override {
        // SI's getInfo1 and getInfo2 must see exactly the snapshot from latch().
        if (s.latched) return;
        flush();
        if (build(m_prepared,false)!=D6_OK)
            m_status=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"external D6 inspection failed");
    }
    bool getPhysXTgsJointRows(btPhysXTgsJointRows& out) override {
        if (s.latched) { out=m_prepared; return true; }
        if (s.manager && s.manager->stepping_ && !s.world->getConstraintLifecycle().busy()) {
            // The world's category probe runs even on zero-step calls. Do
            // not enter the provider here. Real errors stop both routes in latch.
            out.m_owner=this;
            out.m_rows.resize(0);
            return s.attached();
        }
        return build(out,false)==D6_OK;
    }
};

void Joint::State::invalidate() {
    if (advanced) {
        advanced->cache.valid=0;
        advanced->reusable=false;
        advanced->info=CacheInfo();
        advanced->valid=false;
    }
    latched=false;
    if (typed) static_cast<Reference*>(typed.get())->flush();
    owner()->internalSetAppliedImpulse(0);
    // Clearing the latest feedback does not repair a broken host joint.
    owner()->onPhysXTgsFeedback(btPhysXTgsFeedback());
}

bool Joint::State::setReferenceFrames(const Parameters& p) {
    return static_cast<Reference*>(typed.get())->configure(p);
}
D6Status Joint::State::attachReference(Backend route) {
    typed.reset(new Reference(*this));
    if (advanced) {
        auto settings=typed->getPhysXTgsSettings();
        settings.m_disablePreprocessing=true;
        if (!typed->setPhysXTgsSettings(settings)) return D6_HOST_REJECTED;
    }
    for (int i=0;i<2;++i)
        if (!typed->setActorToCom(i,transform(ends[i].actorInCom)).isOk()) return D6_INVALID;
    if (!setReferenceFrames(config)) return D6_INVALID;
    world->addConstraint(typed.get(),true);
    if (!world->setConstraintBackend(typed.get(),host(route)).isOk()) {
        world->removeConstraint(typed.get());
        return D6_HOST_REJECTED;
    }
    return D6_OK;
}
D6Status Joint::State::latchReference() {
    return static_cast<Reference*>(typed.get())->latch();
}

bool World::containsId(uint64_t id) const noexcept {
    for (const auto& s:handles_) if (s->diag.id==id) return true;
    return false;
}
void World::forget(Joint::State* item) noexcept {
    if (cacheSolver_) {
        for (auto it=cacheOwners_.begin();it!=cacheOwners_.end();++it)
            if (it->second==item) { cacheOwners_.erase(it); break; }
    }
    const auto it=std::find_if(handles_.begin(),handles_.end(),
        [item](const std::shared_ptr<Joint::State>& h){return h.get()==item;});
    if (it!=handles_.end()) handles_.erase(it);
}
bool World::referenced(btTypedConstraint* ref,bool disconnect) {
    bool found=false;
    for (int i=getNumConstraints()-1;i>=0;--i) {
        auto* c=getConstraint(i);
        const bool gear=c->getConstraintType()==PHYSX_GEAR_CONSTRAINT_TYPE;
        if (!gear && c->getConstraintType()!=PHYSX_RACK_AND_PINION_CONSTRAINT_TYPE) continue;
        auto* coupling=static_cast<btPhysXCouplingConstraint*>(c);
        if (coupling->getReference(0)!=ref && coupling->getReference(1)!=ref) continue;
        if (!disconnect) return true;
        found=true;
        btPhysXTgsDynamicsWorld::removeConstraint(c);
        if (gear) static_cast<btPhysXGearConstraint*>(c)->setHinges(nullptr,nullptr);
        else static_cast<btPhysXRackAndPinionConstraint*>(c)->setJoints(nullptr,nullptr);
    }
    return found;
}
void World::removeConstraint(btTypedConstraint* c) {
    if (!c || getConstraintLifecycle().busy()) return;
    for (auto& h:handles_) if (h->typed.get()==c) {
        auto pin=h;
        referenced(c,true);
        btPhysXTgsDynamicsWorld::removeConstraint(c);
        pin->onConstraintRelease();
        pin->typed.reset();
        return;
    }
    btPhysXTgsDynamicsWorld::removeConstraint(c);
}
void World::removeRigidBody(btRigidBody* b) {
    if (!b || getConstraintLifecycle().busy()) return;
    for (size_t i=handles_.size();i>0;--i) {
        auto* c=handles_[i-1]->typed.get();
        if (c && (&c->getRigidBodyA()==b || &c->getRigidBodyB()==b)) removeConstraint(c);
    }
    btPhysXTgsDynamicsWorld::removeRigidBody(b);
}
void World::collect() noexcept {
    for (size_t i=handles_.size();i>0;--i) {
        auto h=handles_[i-1];
        if (h->typed && h->retired) removeConstraint(h->typed.get());
    }
}
World::~World() {
    dropRestored(true);
    // Custom constraints are owned by the base lifecycle. Detach its observer
    // before destruction of this class's vector. Typed constraints are ours.
    while (!handles_.empty()) {
        auto h=handles_.back();
        if (h->typed) removeConstraint(h->typed.get());
        else { h->manager=nullptr; handles_.pop_back(); }
    }
}

int World::stepSimulation(btScalar dt,int maxSteps,btScalar fixedDt) {
    if (stepping_ || getConstraintLifecycle().busy()) return -1;
    status_=D6_OK;
    started_=true;
    stepping_=true;
    const int steps=btPhysXTgsDynamicsWorld::stepSimulation(dt,maxSteps,fixedDt);
    stepping_=false;
    dropRestored(false);
    if (steps<0 && status_==D6_OK) {
        // The host rejected the request before entering the substep hook.
        status_=D6_HOST_REJECTED;
        for (auto& h:handles_) {
            h->diag.hasLastBatch=false;
            h->diag.lastStatus=status_;
            if (h->advanced) h->invalidate();
        }
    }
    return status_==D6_OK?steps:-1;
}
void World::internalSingleStepSimulation(btScalar dt) {
    if (status_!=D6_OK || !getTgsStatus().isOk()) return;
    for (auto& h:handles_) h->checkpoint(dt);
    // Typed constraints have no connector callback. Validate them here, before
    // the first solver is run, including worlds containing only SI constraints.
    for (auto& h:handles_) if (h->typed) {
        auto* c=h->typed.get();
        if (!c->isEnabled() || c->isBroken() || !getConstraintLifecycle().isConstraintInSimulation(*c)) continue;
        status_=h->latchReference();
        if (status_!=D6_OK) break;
    }
    if (status_==D6_OK) {
        btPhysXTgsDynamicsWorld::internalSingleStepSimulation(dt);
        if (!getTgsStatus().isOk()) {
            status_=D6_HOST_REJECTED;
            for (auto& h:handles_) if (h->diag.lastStatus!=D6_OK && h->diag.lastStatus!=D6_HOST_REJECTED) {
                status_=h->diag.lastStatus;
                break;
            }
        }
    }
    if (status_==D6_OK) for (auto& h:handles_) if (h->diag.lastStatus!=D6_OK) {
        status_=h->diag.lastStatus;
        break;
    }
    for (auto& h:handles_) h->finish(status_==D6_OK,dt);
}
}
}
