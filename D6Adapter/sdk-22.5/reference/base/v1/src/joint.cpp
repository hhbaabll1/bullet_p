#include <d6r/host.h>
#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>
#include "state.hpp"

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif

D6Status capabilities(const Session& s,Capabilities& out) noexcept {
    if (!s.ready()) return D6_NOT_LOADED;
    out=Capabilities();
    out.links=!s.policy();
    if (s.policy()) {
        out.customPreprocessing=out.exactZeroOmission=out.externalImpulseReuse=true;
        out.ordinaryPgsWarmStart=out.tinyScaledTypedPgs=true;
    }
    return D6_OK;
}

Joint::~Joint() {
    if (alive() && destroy()!=D6_OK) {
        // Registered connectors are borrowed by the host until release.
        // Never leave a dangling token if an owner disappears mid-simulation.
        state_->retired=state_;
    }
}
bool Joint::alive() const noexcept { return state_ && state_->ready(); }
D6Status Joint::collectRetired(btPhysXTgsDynamicsWorld& w) noexcept {
    if (w.getConstraintLifecycle().busy()) return D6_BUSY;
    if (auto* world=dynamic_cast<World*>(&w)) world->collect();
    for (int i=w.getNumConstraints()-1;i>=0;--i) {
        auto* base=w.getConstraint(i);
        if (base->getConstraintType()!=PHYSX_CUSTOM_CONSTRAINT_TYPE) continue;
        auto* c=static_cast<btPhysXCustomConstraint*>(base);
        if (c->getPrep()!=&State::prepare) continue;
        unsigned type=0;
        auto* s=static_cast<State*>(c->getExternalReference(type));
        if (s && s->retired && !c->release().isOk()) return D6_HOST_REJECTED;
    }
    return D6_OK;
}
D6Status Joint::create(const Session& session,btPhysXTgsDynamicsWorld& w,uint64_t id,
                       Endpoint a,Endpoint b,const Parameters& p,Backend route) {
    return createImpl(session,w,id,a,b,p,route,false);
}
D6Status Joint::rowPolicy(bool value) {
    if(!alive() || state_->sweeps<0 || !state_->advanced)return D6_UNSUPPORTED;
    if(state_->life().busy() || state_->latched)return D6_BUSY;
    if(state_->rowStored!=value) {
        state_->dropCache(D6_REUSE_SOLVER_POLICY_CHANGED);
        state_->rowStored=value;
        state_->rowSample=false;
        auto& a=*state_->advanced;
        a.cache.valid=0;a.reusable=false;a.info=CacheInfo();
    }
    return D6_OK;
}
D6Status Joint::rowSample(bool& stored) const {
    if(!alive() || state_->sweeps<0)return D6_UNSUPPORTED;
    if(!state_->rowSample)return D6X_NO_SAMPLE;
    stored=state_->rowStored;
    return D6_OK;
}
D6Status Joint::createPrepared(const Session& session,World& w,uint64_t id,Endpoint a,Endpoint b,
                               const Parameters& p,Backend route,int sweeps) {
    if(btRowProgramVersion()!=0x00020000u || !session.policy() || btBackendPreparationVersion()!=0x00020001u)return D6_UNSUPPORTED;
    if(sweeps<0 || (route==Backend::PGS && sweeps && sweeps>=w.getSolverInfo().m_numIterations))return D6_INVALID;
    return createImpl(session,w,id,a,b,p,route,true,sweeps);
}
D6Status Joint::createReferenced(const Session& session,World& w,uint64_t id,Endpoint a,Endpoint b,
                                 const Parameters& p,Backend route) {
    return createImpl(session,w,id,a,b,p,route,true);
}
btPhysXD6Constraint* Joint::coordinate() const noexcept {
    return alive()?state_->typed.get():nullptr;
}
D6Status Joint::collectRetired(btPhysXArticulationDynamicsWorld& w,uint64_t id) noexcept {
    auto& registry=w.getConstraintLifecycle();
    if (registry.busy()) return D6_BUSY;
    auto* c=registry.find(id);
    if (!c || c->getPrep()!=&State::prepare) return D6_NO_JOINT;
    unsigned type=0;
    auto* s=static_cast<State*>(c->getExternalReference(type));
    if (!s || !s->retired) return D6_BUSY;
    if (!c->release().isOk()) return D6_HOST_REJECTED;
    return D6_OK;
}
D6Status Joint::createArticulation(const Session& session,btPhysXArticulationDynamicsWorld& w,
                                   uint64_t id,ArticulationEndpoint a,ArticulationEndpoint b,
                                   const Parameters& p,Backend route) {
    return createImpl(session,w,id,a,b,p,route,false);
}
D6Status Joint::createImpl(const Session& session,btDiscreteDynamicsWorld& w,uint64_t id,
                           ArticulationEndpoint first,ArticulationEndpoint second,
                           const Parameters& p,Backend route,bool referenced,int sweeps) {
    auto* rigid=dynamic_cast<btPhysXTgsDynamicsWorld*>(&w);
    auto* art=dynamic_cast<btPhysXArticulationDynamicsWorld*>(&w);
    if (!art && !rigid) return D6_UNSUPPORTED;
    auto& registry=art?art->getConstraintLifecycle():rigid->getConstraintLifecycle();
    auto* manager=dynamic_cast<World*>(&w);
    if (alive() || registry.busy()) return D6_BUSY;
    if (!session.ready()) return D6_NOT_LOADED;
    if (!id || route>Backend::TGS) return D6_INVALID;
    if (registry.find(id) || (manager && manager->containsId(id))) return D6_DUPLICATE_ID;
    if (session.policy() && !manager) return D6_UNSUPPORTED;
    for (auto* end:{&first,&second}) {
        if (end->tree_) {
            if (!art || route!=Backend::TGS) return D6_UNSUPPORTED;
            // Host-owned geometry only. The extended solver binds the actual
            // tree response by identity. Never insert this view into Bullet.
            auto* view=art->getArticulationJointEndpoint(*end->tree_,end->index_);
            if (!view) return D6_INVALID;
            end->rigid_=Endpoint(view,pose(end->tree_->getLink(end->index_)->m_comLocalPose.inverse()));
        } else if (end->rigid_.body && !detail::member(w,*end->rigid_.body)) return D6_INVALID;
    }
    const auto a=first.rigid_,b=second.rigid_;
    if (a.body==b.body) return D6_INVALID;
    if ((!a.body || (a.body->isStaticObject() && !a.body->isKinematicObject())) &&
        (!b.body || (b.body->isStaticObject() && !b.body->isKinematicObject()))) return D6_INVALID;
    auto s=std::make_shared<State>(session,rigid,art,id,a,b);
    s->trees[0]=first.tree_;
    s->trees[1]=second.tree_;
    s->willReference=referenced;
    s->sweeps=sweeps;
    Parameters staged=p;
    bool reset;
    State::Candidate candidate;
    const auto rc=s->stage(staged,route,reset,candidate);
    if (rc!=D6_OK) return rc;
    s->config=staged;
    if (manager && manager->handles_.size()==manager->handles_.capacity())
        manager->handles_.reserve(1+2*manager->handles_.size());
    if (referenced) {
        if (!manager) return D6_UNSUPPORTED;
        const auto rc=s->attachReference(route);
        if (rc!=D6_OK) return rc;
    } else {
        btPhysXConstraintShaderTable table={State::prepare,nullptr,s->flags(p.desc)};
        btPhysXCustomConstraint* c=nullptr;
        if (!registry.createConstraint(id,a.body,b.body,*s,table,sizeof(s->token),host(route),c).isOk())
            return D6_HOST_REJECTED;
        for (int i=0;i<2;++i) {
            const auto& off=s->ends[i].actorInCom;
            if (!s->trees[i] && !identity(off) && !c->setActorToCom(i,btTransform(quat(off.q),vec(off.p))).isOk()) {
                c->release();
                return D6_HOST_REJECTED;
            }
        }
    }
    s->manager=manager;
    if (manager) {
        manager->handles_.push_back(s);
        if (manager->cacheSolver_ && s->advanced) manager->cacheOwners_[s->owner()]=s.get();
    }
    s->changed(true,&candidate);
    state_=std::move(s);
    return D6_OK;
}
D6Status Joint::destroy() noexcept {
    if (!alive()) return D6_NO_JOINT;
    if (state_->life().busy()) return D6_BUSY;
    if (state_->typed) {
        auto& w=*state_->manager;
        if (w.referenced(state_->typed.get(),false)) return D6_BUSY;
        w.removeConstraint(state_->typed.get());
        if (alive()) return D6_HOST_REJECTED;
    } else if (!state_->native->release().isOk()) return D6_HOST_REJECTED;
    state_.reset();
    return D6_OK;
}
D6Status Joint::parameters(Parameters& out) const noexcept {
    if (!alive()) return D6_NO_JOINT;
    out=state_->config;
    return D6_OK;
}
D6Status Joint::setBackend(Backend b) {
    return alive()?update(state_->config,b):D6_NO_JOINT;
}
D6Status Joint::update(const Parameters& p) {
    return alive()?update(p,state_->backend()):D6_NO_JOINT;
}
D6Status Joint::update(const Parameters& p,Backend route) {
    if (!alive()) return D6_NO_JOINT;
    auto& s=*state_;
    if (s.life().busy()) return D6_BUSY;
    Parameters staged=p;
    bool reset;
    State::Candidate candidate;
    const auto rc=s.stage(staged,route,reset,candidate);
    if (rc!=D6_OK) return rc;
    const auto old=s.backend();
    if (s.typed) {
        if (route!=old && !s.routeTo(route)) return D6_HOST_REJECTED;
        if (!s.setReferenceFrames(staged)) {
            if (route!=old) s.routeTo(old);
            return D6_HOST_REJECTED;
        }
        if(s.sourceSetter){
            if(s.config.desc.extended_limits!=staged.desc.extended_limits)s.pairValid=false;
            s.wakeActors();
        }
        s.config=staged;
        s.changed(reset,&candidate);
        return D6_OK;
    }
    const unsigned flags=s.native->getFlags();
    const unsigned next=(flags&~ownedFlags)|s.flags(p.desc);
    if (route!=old && !s.routeTo(route)) return D6_HOST_REJECTED;
    if ((flags!=next && !s.native->setFlags(next).isOk()) || !s.native->markDirty().isOk()) {
        if (route!=old) s.routeTo(old);
        if (flags!=next) s.native->setFlags(flags);
        return D6_HOST_REJECTED;
    }
    s.config=staged;
    s.changed(reset,&candidate);
    return D6_OK;
}
D6Status Joint::info(JointInfo& out) const noexcept {
    if (!alive()) return D6_NO_JOINT;
    out=state_->diag;
    out.backend=state_->backend();
    out.broken=state_->owner()->isBroken();
    out.enabled=state_->owner()->isEnabled();
    out.sleeping=state_->sleeping();
    out.breakForce=state_->owner()->getCommonParameters().m_breakForce;
    out.breakTorque=state_->owner()->getCommonParameters().m_breakTorque;
    out.hostFlags=state_->native?state_->native->getFlags():state_->flags(state_->config.desc);
    const auto& s=*state_;
    const bool ok=s.worldOK() && (!s.manager || s.manager->lastStatus()==D6_OK);
    if (!ok && out.lastStatus==D6_OK) out.lastStatus=D6_HOST_REJECTED;
    // The articulation world skips an extended joint if either tree sleeps.
    // Do not expose the previous substep's reaction in that case.
    const bool skipped=s.multi && (out.sleeping || (s.trees[0] && s.trees[0]->isSleeping()) ||
                                   (s.trees[1] && s.trees[1]->isSleeping()));
    out.feedbackValid=ok && !skipped && out.hasLastBatch && out.lastStatus==D6_OK &&
                      !s.life().busy() && s.owner()->isEnabled() &&
                      s.life().isConstraintInSimulation(*s.owner());
    if (out.feedbackValid && s.batch.count) {
        const auto& f=s.owner()->getPhysXTgsFeedback();
        out.hostLinearImpulse=f.m_linearImpulse;
        out.hostAngularImpulse=f.m_angularImpulse;
        out.forceA=f.m_forceA; out.forceB=f.m_forceB;
        out.torqueA=f.m_torqueA; out.torqueB=f.m_torqueB;
        out.force=out.forceA;
        // Reduce the COM wrench at the source's joint point exactly once.
        // The host angular-impulse accumulator has different SI/TGS conventions.
        out.torque=out.torqueA-vec(s.batch.body0_world_offset).cross(out.forceA);
    }
    return D6_OK;
}
D6Status Joint::frame(unsigned i,FrameSpace space,D6Pose& out) const noexcept {
    if (!alive()) return D6_NO_JOINT;
    if (i>1 || space>FrameSpace::World) return D6_INVALID;
    const auto& s=*state_;
    const auto& end=s.ends[i];
    const auto body=com(end);
    if (!detail::valid(body) || !detail::valid(end.actorInCom)) return D6_INVALID;
    D6Pose value=s.config.desc.frame[i];
    if (end.body && space!=s.config.space[i]) {
        const auto frame=s.local(s.config,i);
        if (space==FrameSpace::World) value=product(body,frame);
        else if (space==FrameSpace::Actor) value=relative(end.actorInCom,frame);
        else value=frame;
    }
    if (!detail::valid(value)) return D6_INVALID;
    out=value;
    return D6_OK;
}
D6Status Joint::preview(D6InputV1& input,D6BatchV1& batch) const noexcept {
    return alive()?state_->inspect(state_->config,true,input,batch,state_->backend()):D6_NO_JOINT;
}
D6Status Joint::lastPrepared(D6InputV1& input,D6BatchV1& batch) const noexcept {
    if (!alive()) return D6_NO_JOINT;
    if (state_->diag.lastStatus!=D6_OK) return state_->diag.lastStatus;
    if (!state_->diag.hasLastBatch) return D6_NO_SAMPLE;
    input=state_->latest; batch=state_->batch;
    return D6_OK;
}
D6Status Joint::lastRows(btPhysXTgsJointRows& out) const {
    if (!alive()) return D6_NO_JOINT;
    const auto& s=*state_;
    if (s.diag.lastStatus!=D6_OK) return s.diag.lastStatus;
    if (!s.diag.hasLastBatch) return D6_NO_SAMPLE;
    // snapshot validates before publishing. Reuse the caller's aligned
    // storage rather than allocating a temporary array on each observation.
    const auto rc=detail::snapshot(s.latest,s.advanced?s.advanced->plan.active:s.batch,out);
    if (rc!=D6_OK) return rc;
    out.m_owner=s.owner();
    out.m_breakForce=s.owner()->getCommonParameters().m_breakForce;
    out.m_breakTorque=s.owner()->getCommonParameters().m_breakTorque;
    out.m_reportResiduals=false;
    out.m_nativeFloatArithmetic=false;
    return D6_OK;
}
// Added to the matching precision namespace. The body poses come from the
// same endpoints as the latched shader input, never from a second world.
D6Status Joint::actorFrame(unsigned k,D6Pose& out) const noexcept {
    if (!alive())return D6_NO_JOINT;
    if(k>1)return D6_INVALID;
    out=state_->ends[k].actorInCom;
    return D6_OK;
}
bool Joint::sourceMode() const noexcept{return alive() && state_->sourceSetter;}
void Joint::enableSourceMode() {
    if(!alive() || state_->sourceSetter || state_->life().busy() || state_->diag.completed)return;
    state_->sourceSetter=true;
    state_->rawValid=false;
    state_->wakeActors();
}
D6Status Joint::sourcePair(D6Quat* out) const noexcept {
    if(!out || !sourceMode() || !state_->config.desc.extended_limits)return D6_INVALID;
    const auto& s=*state_;
    if(!s.pairValid)return D6_NO_SAMPLE;
    D6Quat current[2];
    for(int k=0;k<2;++k){
        current[k]=s.sourceOrientation(k);
        if(!d6b::body(current[k],&s.pair[k]))return D6_SOURCE_REJECTED;
    }
    out[0]=current[0];out[1]=current[1];
    return D6_OK;
}
D6Status Joint::setSourcePair(const D6Quat* in) {
    if(!in || !sourceMode() || !state_->config.desc.extended_limits)return D6_INVALID;
    auto& s=*state_;
    D6Quat candidate[2]={in[0],in[1]};
    for(int k=0;k<2;++k)if(!d6b::seed(candidate[k],s.sourceOrientation(k)))return D6_INVALID;
    if(auto rc=resetContinuity())return rc;
    s.pair[0]=candidate[0];s.pair[1]=candidate[1];s.pairValid=true;
    s.wakeActors();
    return D6_OK;
}

D6Status Joint::resetContinuity(const D6Quat* seed) {
    if (!alive()) return D6_NO_JOINT;
    if (state_->life().busy()) return D6_BUSY;
    if (seed && (!state_->config.desc.extended_limits || !detail::valid(D6Pose{{0,0,0},*seed})))
        return D6_INVALID;
    if (state_->native && !state_->native->markDirty().isOk()) return D6_HOST_REJECTED;
    if (state_->typed && !state_->setReferenceFrames(state_->config)) return D6_HOST_REJECTED;
    state_->changed(true);
    state_->pairValid=false;
    if (seed) { state_->cover=quat(*seed); state_->hasCover=true; }
    return D6_OK;
}
}
}
