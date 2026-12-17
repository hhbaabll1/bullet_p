#include "state.hpp"
#include <algorithm>
#include <cmath>

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
namespace {
const btTransform& poseOf(const Endpoint& e) {
    return e.body?e.body->getCenterOfMassTransform():btTransform::getIdentity();
}
bool assemble(const Endpoint* e,D6MetricV1& m) {
    for (int i=0;i<2;++i) {
        auto* b=e[i].body;
        if (!b || b->isStaticOrKinematicObject()) continue;
        const auto d=b->getInvInertiaDiagLocal();
        if (d.x()<0 || d.y()<0 || d.z()<0 ||
            !(b->getLinearFactor()==btVector3(1,1,1)) ||
            !(b->getAngularFactor()==btVector3(1,1,1))) return false;
        const auto& r=b->getCenterOfMassTransform().getBasis();
        const btMatrix3x3 root=r.scaled(btVector3(btSqrt(d.x()),btSqrt(d.y()),btSqrt(d.z())))*r.transpose();
        m.inverse_mass[i]=detail::narrow(b->getInvMass());
        m.local[i]=pack(d);
        for (int k=0;k<3;++k) {
            m.root[i][k]=pack(root.getColumn(k));
            m.inertia[i][k]=pack(b->getInvInertiaTensorWorld().getColumn(k));
        }
    }
    return true;
}
bool mixedKinds(const D6PolicyPlanV1& p,unsigned i) {
    for (unsigned j=0;j<p.source.count;++j)
        if (p.weights[i][j]!=0 && ((p.active.rows[i].flags^p.source.rows[j].flags)&D6_ANGULAR)) return true;
    return false;
}
bool safeSmall(const D6PolicyPlanV1& p,unsigned i) {
    const auto& m=p.source.mass_scale;
    const auto& r=p.active.rows[i];
    if (m.linear0==1 && m.linear1==1 && m.angular0==1 && m.angular1==1) return false;
    if (!std::isnormal(p.response[i]) || !std::isfinite(1.f/p.response[i]) ||
        !std::isfinite(p.unscaled[i]) || p.unscaled[i]<=std::numeric_limits<float>::epsilon()) return false;
    // SI encodes a multiplier as 1 + (scale - 1). Do not accept loss of the
    // response on that round trip, even if the provider could represent it.
    for (int k=0;k<2;++k) {
        const btScalar scale=k?m.linear1:m.linear0;
        if (p.metric.inverse_mass[k]>0 && !vec(k?r.linear1:r.linear0).isZero() &&
            (1+(scale-1))!=scale) return false;
    }
    return true;
}
}

D6Status Joint::State::build(const D6InputV1& x,btPhysX1DConstraint* rows,unsigned cap,
    btPhysXConstraintInvMassScale& mass,btVector3& offset,btVector3& a,btVector3& b,
    D6BatchV1& raw,Backend route,bool simulation,unsigned& count) const {
    const bool reuse=hit(x);
    if (!advanced) {
        if (reuse) {
            if (batch.count>cap) return D6_CAPACITY;
            const auto rc=detail::shaderRows(x,batch,rows,mass,offset,a,b);
            if (rc!=D6_OK) return rc;
            if (&raw!=&batch) raw=batch;
            count=batch.count;
            return D6_OK;
        }
        const auto rc=detail::basic(session,x,rows,cap,mass,offset,a,b,raw,simulation);
        if (rc==D6_OK) count=raw.count;
        return rc;
    }
    if (simulation && !owner()->getPhysXTgsSettings().m_disablePreprocessing) return D6_HOST_REJECTED;
    D6MetricV1 metric={};
    if (!assemble(ends,metric)) return D6_UNSUPPORTED;
    // The solver plan is private until the whole step succeeds. Never
    // reuse response or spring coefficients on a raw shader cache hit.
    D6PolicyPlanV1 scratch;
    auto& next=simulation?advanced->plan:scratch;
    if (simulation) advanced->valid=false;
    auto rc=detail::scaled(session,x,rows,cap,mass,offset,a,b,metric,next,reuse?&batch:nullptr);
    if (rc!=D6_OK) return rc;
    for (unsigned i=0;i<next.active.count;++i) {
        // TGS reconstructs linear-row angular components from current anchors.
        // A mixed linear/angular PGS projection cannot be represented that way.
        if (route==Backend::TGS && mixedKinds(next,i)) return D6_UNSUPPORTED;
        const bool small=next.classification[i]==D6_RESPONSE_TINY;
        if (small) {
            if (!x.desc.allow_small_scaled_response || !willReference || route!=Backend::PGS ||
                !safeSmall(next,i)) return D6_UNSUPPORTED;
        } else if (next.classification[i]!=D6_RESPONSE_REGULAR) return D6_SOURCE_REJECTED;
        if (simulation && (small || (next.active.rows[i].flags&D6_SPRING))) {
            const auto& r=next.active.rows[i];
            btScalar v=0;
            for (int k=0;k<2;++k) if (const auto* body=ends[k].body) {
                const auto speed=vec(k?r.linear1:r.linear0).dot(body->getLinearVelocity())+
                                 vec(k?r.angular1:r.angular0).dot(body->getAngularVelocity());
                v+=k?-speed:speed;
            }
            D6CoefficientsV1 c;
            rc=session.policy()->coefficients(&r,detail::narrow(duration),next.response[i],
                                              detail::narrow(v),x.desc.allow_small_spring,&c);
            if (rc!=D6_OK) return rc;
        }
    }
    count=next.active.count;
    raw=next.source;
    if (simulation) {
        auto& v=*advanced;
        v.valid=true;
        v.context={};
        v.context.version=D6PREP_ABI_V1; v.context.size=sizeof(v.context);
        v.context.owner=diag.id; v.context.epoch=1; v.context.revision=diag.revision;
        v.context.dt=detail::narrow(duration);
        v.context.position_iterations=1;
        v.context.velocity_iterations=unsigned(std::max(1,world->getSolverInfo().m_numIterations));
        v.context.substep=diag.completed+1;
        v.context.flags=D6_REUSE_SINGLE_STAGE|D6_REUSE_WARM_START|D6_REUSE_ALLOW_MIXED|
            D6_REUSE_ALLOW_SCALED|D6_REUSE_ALLOW_PREPARED|D6_REUSE_ALLOW_BASIS_CHANGE;
    }
    return D6_OK;
}

// Called only from the post-setup hook of the external SI subclass, never
// from the host's private simultaneous SI/TGS iteration or a preview.
bool World::seedFor(btTypedConstraint* owner,int index,btScalar dt,btScalar& value) {
    const auto it=cacheOwners_.find(owner);
    if (it==cacheOwners_.end()) return false;
    auto& h=*it->second;
    auto& v=*h.advanced;
    if (!v.valid || h.duration!=dt || h.preparedRoute!=Backend::PGS || index<0 ||
        unsigned(index)>=v.plan.active.count || !v.cache.valid || !v.reusable) return false;
    if (!index) {
        for (int i=0;i<2;++i) if (!(poseOf(h.ends[i])==v.after[i])) {
            v.info.admission=D6_REUSE_EXTERNAL_POSE_CHANGED;
            return false;
        }
        v.info.admission=h.session.policy()->reuse.predict(&v.cache,&v.plan,&v.context,&v.candidate);
    }
    if (v.info.admission!=D6_REUSE_READY || v.candidate.count!=v.plan.active.count) return false;
    value=v.candidate.velocity[index];
    return true;
}
void World::collectImpulse(btTypedConstraint* owner,int index,btScalar impulse,btScalar dt,btScalar seed) {
    const auto it=cacheOwners_.find(owner);
    if (it==cacheOwners_.end()) return;
    auto& h=*it->second;
    if (h.duration!=dt || h.preparedRoute!=Backend::PGS) return;
    auto& v=*h.advanced;
    if (index<0 || unsigned(index)>=v.plan.active.count) return;
    v.ordinarySI=true;
    v.mask|=1u<<index;
    v.totals[index]=detail::narrow(impulse);
    if (seed!=0) ++v.info.seeded;
    v.info.maxSeed=btMax(v.info.maxSeed,btFabs(seed));
}
void Joint::State::commitCache(bool ok,btScalar) {
    auto& v=*advanced;
    v.cache.valid=0;
    v.reusable=false;
    if (!ok || !diag.hasLastBatch || retired) {
        v.valid=false;
        v.info=CacheInfo();
        return;
    }
    const auto n=v.plan.active.count;
    if (owner()->isBroken() || !n || preparedRoute!=Backend::PGS || v.mask!=((1u<<n)-1)) return;
    auto rc=session.policy()->reuse.capture(&v.plan,&v.context,nullptr,v.totals,n,&v.cache);
    if (rc!=D6_REUSE_READY) {
        v.info.admission=rc;
        return;
    }
    if (!v.ordinarySI) return;
    v.info.captured=n;
    v.reusable=true;
    for (int i=0;i<2;++i) v.after[i]=poseOf(ends[i]);
}

D6Status Joint::lastPlan(D6PolicyPlanV1& out) const {
    if (!alive()) return D6_NO_JOINT;
    if (state_->life().busy()) return D6_BUSY;
    const auto* v=state_->advanced.get();
    if (!v) return D6_UNSUPPORTED;
    if (!v->valid || !state_->diag.hasLastBatch) return D6_NO_SAMPLE;
    out=v->plan;
    return D6_OK;
}
D6Status Joint::lastImpulseSnapshot(D6CacheV1& out) const {
    if (!alive()) return D6_NO_JOINT;
    if (state_->life().busy()) return D6_BUSY;
    const auto* v=state_->advanced.get();
    if (!v) return D6_UNSUPPORTED;
    if (!v->cache.valid || !state_->diag.hasLastBatch) return D6_NO_SAMPLE;
    out=v->cache;
    return D6_OK;
}
D6Status Joint::lastImpulseCache(D6CacheV1& out) const {
    if (!alive()) return D6_NO_JOINT;
    if (state_->life().busy()) return D6_BUSY;
    if (!state_->advanced) return D6_UNSUPPORTED;
    if (!state_->advanced->reusable) return D6_NO_SAMPLE;
    return lastImpulseSnapshot(out);
}
D6Status Joint::cacheInfo(CacheInfo& out) const {
    if (!alive()) return D6_NO_JOINT;
    if (state_->life().busy()) return D6_BUSY;
    if (!state_->advanced) return D6_UNSUPPORTED;
    out=state_->advanced->info;
    return D6_OK;
}
}
}
