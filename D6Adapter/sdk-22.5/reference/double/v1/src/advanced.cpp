#include <stdexcept>
#include "state.hpp"
#include <BulletDynamics/ConstraintSolver/btSolverConstraint.h>
#include "island.hpp"
#include "warm.hpp"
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
bool assemble(const Endpoint* e,D6MetricV1& m,bool island) {
    for (int i=0;i<2;++i) {
        auto* b=e[i].body;
        if (!b || b->isStaticOrKinematicObject()) continue;
        const auto d=b->getInvInertiaDiagLocal();
        if (d.x()<0 || d.y()<0 || d.z()<0 ||
            !(b->getLinearFactor()==btVector3(1,1,1)) ||
            !(b->getAngularFactor()==btVector3(1,1,1))) return false;
        if(island){
            m.inverse_mass[i]=island32::narrow(b->getInvMass());
            m.local[i]=pack(d);
            island32::metric(*b,m,i);
            continue;
        }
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
bool safeSmall(const D6PolicyPlanV1& p,unsigned i,bool direct) {
    const auto& m=p.source.mass_scale;
    const auto& r=p.active.rows[i];
    if (m.linear0==1 && m.linear1==1 && m.angular0==1 && m.angular1==1) return false;
    if (!std::isnormal(p.response[i]) || !std::isfinite(1.f/p.response[i]) ||
        !std::isfinite(p.unscaled[i]) || p.unscaled[i]<=std::numeric_limits<float>::epsilon()) return false;
    if(direct)return true;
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

// Work around the two absolute float translations in the source row ABI.
// Change the origin of EACH body to its joint anchor for construction only.
// Restore the covectors to COM space BEFORE scaling, sorting or projection.
namespace {
struct PairGeometry {
    btVector3 x[2],r[2],p[2],gap;
    PairGeometry(const Endpoint* ends,const D6InputV1& in){
        for(int k=0;k<2;++k){
            const auto& t=poseOf(ends[k]);
            x[k]=t.getOrigin();
            r[k]=t.getBasis()*detail::vec(in.desc.frame[k].p);
            p[k]=x[k]+r[k];
        }
        gap=(x[1]-x[0])+(r[1]-r[0]);
    }
    btVector3 arm(int k) const {return k?r[1]:(x[1]-x[0])+r[1];}
    D6Status source(const Session& session,const D6InputV1& in,D6BatchV1& raw) const {
        D6InputV1 local=in;
        local.body[0].p={};
        local.body[1].p=detail::pack(gap);
        if(!detail::finite(local.body[1].p))return D6_INVALID;
        for(auto& frame:local.desc.frame)frame.p={};
        if(auto rc=ProviderAccess::write(session,local,raw,D6PREP_MAX_ROWS))return rc;
        if(raw.count>D6PREP_MAX_ROWS)return D6_CAPACITY;
        for(unsigned i=0;i<raw.count;++i){
            auto& row=raw.rows[i];
            if(row.flags&D6_ANGULAR)continue;
            // The provider's A lock term includes the simultaneous correction
            // for all locked axes. Preserve it in the change of reference point.
            const auto u=detail::vec(row.linear0),v=detail::vec(row.linear1);
            row.angular0=detail::pack(detail::vec(row.angular0)+r[0].cross(u));
            row.angular1=detail::pack(detail::vec(row.angular1)+r[1].cross(v));
            if(!detail::finite(row.angular0)||!detail::finite(row.angular1))return D6_INVALID;
        }
        for(int k=0;k<2;++k){
            raw.anchor[k]=detail::pack(p[k]);
            if(!detail::finite(raw.anchor[k]))return D6_INVALID;
        }
        raw.body0_world_offset=detail::pack(arm(0));
        return detail::finite(raw.body0_world_offset)?D6_OK:D6_INVALID;
    }
    btVector3 correction(const D6InputV1& in,unsigned locked) const {
        btVector3 c(0,0,0);
        if(locked&7){
            const btMatrix3x3 m(detail::quat(in.body[0].q)*detail::quat(in.desc.frame[0].q));
            for(int i=0;i<3;++i)if(locked&(1u<<i)){
                const auto a=m.getColumn(i);
                c-=a*a.dot(gap);
            }
        }
        return c;
    }
};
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
    auto* driver=btTwo::get(world);
    if (!assemble(ends,metric,simulation && driver && driver->spatial==D6Z_ISLAND32)) return D6_UNSUPPORTED;
    // The solver plan is private until the whole step succeeds. Never
    // reuse response or spring coefficients on a raw shader cache hit.
    D6PolicyPlanV1 scratch;
    auto& next=simulation?advanced->plan:scratch;
    if (simulation) advanced->valid=false;
    const bool local=route==Backend::PGS && relativeBuild();
    D6Status rc;
    if(local){
        PairGeometry geometry(ends,x);
        D6BatchV1 centered;
        if((rc=geometry.source(session,x,centered)))return rc;
        rc=detail::scaled(session,x,rows,cap,mass,offset,a,b,metric,next,&centered);
        if(rc)return rc;
        b=geometry.p[1];a=b+geometry.correction(x,next.active.locked);
        offset=geometry.arm(0);
    }else{
        rc=detail::scaled(session,x,rows,cap,mass,offset,a,b,metric,next,reuse?&batch:nullptr);
        if(rc)return rc;
    }
    if(simulation && driver && driver->spatial){
        if(!spatial)spatial.reset(new D6ZInfoV2);
        auto& z=*spatial;z=D6ZInfoV2{};
        z.version=D6Z_ABI_V2;z.size=sizeof z;z.mode=driver->spatial;
        z.position_bytes=local?8:4;z.order=UINT32_MAX;
        z.source_count=next.source.count;z.active_count=next.active.count;
        PairGeometry geometry(ends,x);
        for(int i=0;i<3;++i){
            z.gap[i]=geometry.gap[i];
            for(int k=0;k<2;++k)z.arm[k][i]=geometry.arm(k)[i];
        }
        for(unsigned i=0;i<z.source_count;++i)z.error[i]=next.source.rows[i].geometric_error;
    }else if(simulation && spatial)spatial->mode=0;
    for (unsigned i=0;i<next.active.count;++i) {
        // TGS reconstructs linear-row angular components from current anchors.
        // A mixed linear/angular PGS projection cannot be represented that way.
        if (route==Backend::TGS && (sweeps<0 || !willReference) && mixedKinds(next,i)) return D6_UNSUPPORTED;
        const bool small=next.classification[i]==D6_RESPONSE_TINY;
        if (small) {
            if (!x.desc.allow_small_scaled_response || !willReference || route!=Backend::PGS ||
                !safeSmall(next,i,sweeps>=0 && willReference)) return D6_UNSUPPORTED;
        } else if (next.classification[i]!=D6_RESPONSE_REGULAR) return D6_SOURCE_REJECTED;
        const bool liveDouble=response64 && route==Backend::PGS && (sweeps>=0 || small);
        if (simulation && !liveDouble && (small || (next.active.rows[i].flags&D6_SPRING))) {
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
        if(sweeps>=0 && rowStored && route==Backend::PGS)v.context.flags|=D6_REUSE_STORED_DELTA;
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
    if(btTwo::get(this))return false;
    if(h.common)return false; // shared cache owns its seed, even with CacheSolver installed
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
// Compiled in the host binding. Own only live provenance and phase history.
// All row algebra, certification, QR and clamping stay in the pinned provider.
D6Status Joint::phaseSample(D6TTraceV2& out) const {
    if(!alive() || state_->sweeps<0)return D6_UNSUPPORTED;
    if(state_->life().busy() || state_->latched)return D6_BUSY;
    if(!state_->phase || !state_->phase->completed ||
       (!state_->diag.hasLastBatch && !(state_->phase->broken && state_->owner()->isBroken())))return D6X_NO_SAMPLE;
    out=*state_->phase;return D6_OK;
}
D6Status Joint::cachePolicy(uint64_t token,const D6COptionsV2& options,D6PApiV2 projection) {
    if(!alive() || state_->sweeps<0 || !state_->advanced || !projection.project ||
       btCacheVersion()!=D6C_ABI_V2)return D6_UNSUPPORTED;
    auto& s=*state_;
    if(s.life().busy() || s.latched)return D6_BUSY;
    if(!s.common) {
        auto c=std::unique_ptr<State::Cache>(new State::Cache());
        c->substep=s.diag.completed;
        c->options=options;c->token=token;c->projection=projection;
        s.common=std::move(c);
        s.advanced->cache.valid=0;s.advanced->reusable=false;
        s.advanced->info=CacheInfo();
    } else if(s.common->options.flags!=options.flags ||
              s.common->options.reuse_flags!=options.reuse_flags) {
        s.dropCache(D6_REUSE_SOLVER_POLICY_CHANGED);
        s.common->options=options;
    }
    return D6_OK;
}
D6Status Joint::clearCacheHistory() {
    if(!alive() || !state_->common)return D6_UNSUPPORTED;
    if(state_->life().busy() || state_->latched)return D6_BUSY;
    state_->dropCache(D6_REUSE_NO_HISTORY);return D6_OK;
}
D6Status Joint::readCache(D6CReportV2* report,D6CSnapshotV2* snapshot) const {
    if(!alive() || state_->sweeps<0)return D6_UNSUPPORTED;
    if(state_->life().busy() || state_->latched)return D6_BUSY;
    const auto& s=*state_;
    if(!s.common || !s.owner()->isEnabled() || s.owner()->isBroken() || !s.attached() ||
       s.backend()!=s.preparedRoute || !s.diag.hasLastBatch)return D6X_NO_SAMPLE;
    const auto& c=*s.common;
    if(report){
        if(!c.published)return D6X_NO_SAMPLE;
        if(c.ordered && !c.ordered[0].legacy_candidate)return D6_UNSUPPORTED;
        *report=c.report;
    }
    if(snapshot){
        if(!c.sampled)return D6X_NO_SAMPLE;
        if(c.ordered && !c.ordered[0].legacy_snapshot)return D6_UNSUPPORTED;
        snapshot->version=D6C_ABI_V2;snapshot->size=sizeof *snapshot;
        snapshot->context=c.report.context;snapshot->plan=s.advanced->plan;snapshot->map=c.snapshot;
    }
    return D6_OK;
}
void Joint::State::dropCache(D6ReuseResult why) {
    if(!common)return;
    auto& c=*common;
    if(c.ordered){c.ordered[0]={};c.ordered[1]={};}
    c.reason=why;c.sampled=c.published=false;c.visited=0;
    if(c.epoch==UINT64_MAX)c.exhausted=true;else ++c.epoch;
    advanced->cache.valid=0;advanced->reusable=false;advanced->info=CacheInfo();
}

void Joint::State::beginCache(btPrepared1D& p){
    auto& c=*common;
    auto& v=*advanced;
    auto& d=c.report;
    d={};d.version=D6C_ABI_V2;d.size=sizeof d;
    d.active_count=v.plan.active.count;d.source_count=v.plan.source.count;
    d.admission=c.reason;d.capture=D6_REUSE_NO_HISTORY;
    const auto& e=p.cache;
    const bool tgs=preparedRoute==Backend::TGS;
    d.backend=tgs?D6X_TGS:D6X_PGS;
    d.route=tgs?(e.mixed?D6X_ROUTE_3B:D6X_ROUTE_2):(e.mixed?D6X_ROUTE_3A:D6X_ROUTE_1);
    d.cpu=e.cpu;d.native_float=e.native;
    d.position_iterations=e.positions;d.velocity_iterations=e.velocities;
    auto* pair=btTwo::get(world);
    const bool request=(c.options.flags&D6C_APPLY)!=0 && (!pair || pair->warm);
    auto& x=d.context;
    x.version=D6PREP_ABI_V1;x.size=sizeof x;
    x.owner=c.token;x.epoch=c.epoch;x.revision=diag.revision;x.substep=c.substep;
    x.dt=detail::narrow(duration);
    // V1 encodes a single sweep family as the sole velocity total. A
    // position-only interleaved budget retains a separate position total.
    x.position_iterations=btMax(1u,e.positions);x.velocity_iterations=btMax(1u,e.velocities);
    x.flags=c.options.reuse_flags;
    if(pair && pair->restart)x.flags|=D6_REUSE_RESTART_VELOCITY;
    if(e.single)x.flags|=D6_REUSE_SINGLE_STAGE;
    if(request)x.flags|=D6_REUSE_WARM_START;
    if(rowStored && !tgs)x.flags|=D6_REUSE_STORED_DELTA;
    v.context=x;
    const auto signature=unsigned(d.route)|(d.native_float<<4)|(d.cpu<<5)|
        (unsigned(e.groupScaled)<<6)|(unsigned(e.single)<<7)|
        (unsigned(!e.velocities)<<8)|(unsigned(pair!=nullptr)<<9)|(pair?(pair->flags<<10):0u)|(pair && pair->ordered?1u<<28:0u)|(pair && pair->continuous?1u<<27:0u)|
        (pair && pair->continuous && btTwo::width(*pair,ends[0].body)==4?1u<<26:0u)|
        (pair && pair->continuous && btTwo::width(*pair,ends[1].body)==4?1u<<25:0u)|
        (pair?pair->spatial<<22:0u);
    const int mode=world->getSolverInfo().m_solverMode;
    d.had_history=v.cache.valid;
    bool pose=false,changed=false,kinematic=false;
    for(int i=0;i<2;++i){
        auto* b=ends[i].body;
        const btVector3 m(b?b->getInvMass():0,b?btScalar(b->isKinematicObject()):0,b?btScalar(b->isStaticObject()):1);
        const btVector3 inv=b?b->getInvInertiaDiagLocal():btVector3(0,0,0);
        if(v.cache.valid){
            pose|=!(poseOf(ends[i])==v.after[i]);
            changed|=!(m==c.mass[i]) || !(inv==c.inertia[i]);
        }
        c.mass[i]=m;c.inertia[i]=inv;
        kinematic|=b && b->isKinematicObject();
    }
    const auto* keys=!tgs?btTwo::nativePeers():nullptr;
    bool peersChanged=false;
    if(keys){
        peersChanged=c.nativePeers!=*keys;
        if(peersChanged)c.nativePeers=*keys;
    }else c.nativePeers.clear();
    bool tgsPolicy=false;
    if(tgs){
        auto* scope=btTwo::TgsWindow::top();
        if(!scope || scope->world!=world || !scope->layout)
            throw std::runtime_error("missing TGS cache scope");
        scope->check(c.tgsLayout,peersChanged,tgsPolicy);
    }else c.tgsLayout.reset();
    if(c.ordered)d6w::reset(c.ordered[1],jPolicy,duration);
    const bool enabled=c.options.flags&D6C_CACHE;
    if(!enabled || c.exhausted)d.admission=D6_REUSE_NO_HISTORY;
    else if(!v.cache.valid){
        if(v.plan.mode>=D6_PRE_ORTHOGONAL && !(x.flags&D6_REUSE_ALLOW_MIXED))
            d.admission=D6_REUSE_UNSUPPORTED_PREPROCESSING;
    }
    else if(pose)d.admission=D6_REUSE_EXTERNAL_POSE_CHANGED;
    else if(changed)d.admission=D6_REUSE_MASS_CHANGED;
    else if(duration!=c.lastDt)d.admission=D6_REUSE_TIME_STEP_CHANGED;
    else if(tgsPolicy || c.signature!=signature || c.solverMode!=mode || c.fpMode!=detail::fpMode())
        d.admission=D6_REUSE_SOLVER_POLICY_CHANGED;
    else if(peersChanged)d.admission=D6_REUSE_TOPOLOGY_CHANGED;
    else if(request && (((e.groupScaled || v.plan.active.mass_scale.linear0!=1 || v.plan.active.mass_scale.linear1!=1 ||
                           v.plan.active.mass_scale.angular0!=1 || v.plan.active.mass_scale.angular1!=1) && !(x.flags&D6_REUSE_ALLOW_SCALED)) ||
             (kinematic && !(x.flags&D6_REUSE_KINEMATIC_ANCHORS))))
        d.admission=D6_REUSE_SOLVER_POLICY_CHANGED;
    else if(c.ordered){
        D6CandidateV1 preview{};
        d.admission=d6w::predict(session.policy()->reuse,v.cache,v.plan,x,c.ordered[0],preview,c.ordered[1]);
        if(d.admission==D6_REUSE_READY)d.candidate=preview;
        else d6w::reset(c.ordered[1],jPolicy,duration);
    }else d.admission=session.policy()->reuse.predict(&v.cache,&v.plan,&x,&d.candidate);
    c.lastDt=duration;c.solverMode=mode;c.signature=signature;c.fpMode=detail::fpMode();
    c.reason=D6_REUSE_NO_HISTORY;
    if(d.admission!=D6_REUSE_READY)return;
    auto* ext=dynamic_cast<btBackendPreparation*>(owner());
    if(!ext || d.candidate.count!=d.active_count){d.admission=D6_REUSE_TOPOLOGY_CHANGED;return;}
    // Validate and stage both phases before publishing anything.
    btScalar checked[2][D6PREP_MAX_ROWS]{};
    const bool restart=pair && pair->restart && request;
    for(unsigned i=0;i<d.active_count;++i){
        const auto* q=ext->prepared1D(int(i));
        if(!q || !q->ready || !(q->response>0) || !(q->lower<=q->upper)){
            d.admission=D6_REUSE_INVALID_INPUT;return;
        }
        double lo=q->lower,hi=q->upper;
        // A real float backend must never round a seed past a physical bound.
        const bool fp32=c.ordered && ((!tgs && jPolicy==D6J_SOURCE32) || (tgs && e.native));
        if(fp32){
            lo=d6j::bound<float>(lo,true);hi=d6j::bound<float>(hi,false);
            if(!(lo<=hi)){d.admission=D6_REUSE_INVALID_INPUT;return;}
        }
        for(int f=0;f<2;++f){
            if(f!=int(e.single) && !(f==1 && restart))continue;
            const double v=c.ordered?c.ordered[1].candidate[f][i]:
                double(f?d.candidate.velocity[i]:d.candidate.position[i]);
            const double z=std::max(lo,std::min(hi,v));
            const double applied=fp32?double(d6j::value<float>(z)):z;
            if(!std::isfinite(v)||!std::isfinite(applied)){d.admission=D6_REUSE_INVALID_INPUT;return;}
            if(v!=z)d.clamped_rows|=1u<<i;
            checked[f][i]=btScalar(applied);
        }
    }
    if(request)for(unsigned i=0;i<d.active_count;++i){
        d.seed[i]=checked[int(e.single)][i];
        if(restart)pair->history[ext->prepared1D(int(i))].velocitySeed=checked[1][i];
        if(c.ordered)for(int f=0;f<2;++f)c.ordered[1].seed[f][i]=checked[f][i];
    }
}
bool Joint::State::supplyCache(void* ptr,int active,btScalar& total){
    auto& s=*static_cast<State*>(ptr);
    auto& c=*s.common;
    auto* ext=dynamic_cast<btBackendPreparation*>(s.owner());
    auto* row=ext?ext->prepared1D(active):nullptr;
    if(!s.latched || !row || !row->ready || active<0 || unsigned(active)>=s.advanced->plan.active.count)
        throw std::runtime_error("unprepared cache row");
    const unsigned bit=1u<<active;
    if(c.visited&bit)throw std::runtime_error("duplicate cache row");
    if(!c.visited)s.beginCache(*row);
    c.visited|=bit;
    auto& d=c.report;
    if(auto* phase=btTwo::get(s.world))if(!phase->warm)return false;
    if(d.admission!=D6_REUSE_READY || !(c.options.flags&D6C_APPLY))return false;
    if(auto* pair=btTwo::get(s.world))if(pair->restart && pair->warm){
        auto& entry=pair->history.at(row);
        entry.hasVelocity=true;
        if(entry.velocitySeed!=0)d.nonzero_seed_rows|=bit;
        d.velocity_seed_rows|=bit;
    }
    total=btScalar(d.seed[active]);
    if(total!=0)d.nonzero_seed_rows|=bit;
    (row->cache.single?d.velocity_seed_rows:d.position_seed_rows)|=bit;
    return true;
}
void Joint::State::finishCache(bool ok,btScalar dt){
    auto& c=*common;
    auto& v=*advanced;
    auto& d=c.report;
    v.cache.valid=0;v.reusable=false;v.info=CacheInfo();
    if(!ok || !diag.hasLastBatch || retired || !owner()->isEnabled() || owner()->isBroken() ||
       !v.valid || c.exhausted){
        v.valid=false;
        dropCache(D6_REUSE_NO_HISTORY);return;
    }
    if(!c.options.flags)return;
    const unsigned n=v.plan.active.count;
    if(!n){
        // No solver batch was constructed. Keep a legal empty snapshot,
        // never carry an earlier nonempty seed across this gap.
        dropCache(D6_REUSE_TOPOLOGY_CHANGED);
        d={};d.version=D6C_ABI_V2;d.size=sizeof d;
        d.source_count=v.plan.source.count;d.backend=preparedRoute==Backend::TGS?D6X_TGS:D6X_PGS;
        d.context=v.context;d.context.owner=c.token;d.context.epoch=c.epoch;d.context.substep=c.substep;
        d.context.flags=c.options.reuse_flags;
        d.context.position_iterations=d.context.velocity_iterations=0;
        d.context.dt=detail::narrow(dt);d.context.revision=diag.revision;
        d.admission=d.capture=D6_REUSE_NO_HISTORY;
    }
    auto* ext=dynamic_cast<btBackendPreparation*>(owner());
    if(!ext || c.visited!=((1u<<n)-1)){dropCache(D6_REUSE_NO_HISTORY);return;}
    D6PInputV2 data{};
    data.version=D6P_ABI_V2;data.size=sizeof data;data.count=n;
    const bool single=d.context.flags&D6_REUSE_SINGLE_STAGE;
    data.phases=!n?0u:single?unsigned(D6P_SINGLE):unsigned(D6P_POSITION);
    if(n && !single && d.velocity_iterations)data.phases|=D6P_VELOCITY;
    for(unsigned i=0;i<n;++i){
        const auto* p=ext->prepared1D(int(i));
        if(!p || !p->ready || !(p->positionCount+p->velocityCount) || p->cache.slot>=n){
            dropCache(D6_REUSE_NO_HISTORY);return;
        }
        const auto b=p->cache.slot;
        data.backend_to_active[b]=i;
        if(single)data.total[0][b]=p->positionImpulse;
        else {
            data.total[1][b]=p->positionImpulse;
            // Springs skip the TGS velocity solve. Their stored total persists.
            data.total[2][b]=p->velocityCount?p->velocityImpulse:p->positionImpulse;
        }
    }
    if(c.ordered){
        if(!n)d6w::reset(c.ordered[1],jPolicy,dt);
        if(!d6w::project(c.projection,v.plan,data,c.snapshot,c.ordered[1])){
            dropCache(D6_REUSE_INVALID_INPUT);return;
        }
        c.ordered[0]=c.ordered[1];
    }else if(c.projection.project(&v.plan,sizeof v.plan,&data,sizeof data,&c.snapshot,sizeof c.snapshot)!=D6_OK){
        dropCache(D6_REUSE_INVALID_INPUT);return;
    }
    c.sampled=c.options.flags&D6C_SNAPSHOT;
    if(!(c.options.flags&D6C_CACHE))return;
    c.published=true;
    v.info.admission=d.admission;
    if(!n)return;
    d.capture=session.policy()->reuse.capture(&v.plan,&d.context,
        single?nullptr:c.snapshot.active[1],c.snapshot.active[single?0:(d.velocity_iterations?2:1)],n,&v.cache);
    if(d.capture!=D6_REUSE_READY){
        c.reason=c.snapshot.transform_status?D6ReuseResult(c.snapshot.transform_status):d.capture;
        v.cache.valid=0;return;
    }
    v.info.captured=n;v.reusable=true;
    for(unsigned i=0;i<n;++i)if(d.nonzero_seed_rows&(1u<<i)){
        ++v.info.seeded;v.info.maxSeed=btMax(v.info.maxSeed,btFabs(btScalar(d.seed[i])));
    }
    if(auto* pair=btTwo::get(world))for(unsigned i=0;i<n;++i)if(d.velocity_seed_rows&(1u<<i)){
        const auto& entry=pair->history.at(ext->prepared1D(int(i)));
        v.info.maxSeed=btMax(v.info.maxSeed,btFabs(entry.velocitySeed));
    }
    for(int i=0;i<2;++i)v.after[i]=poseOf(ends[i]);
}

void Joint::State::commitCache(bool ok,btScalar dt) {
    if(!common && btTwo::get(world)){
        advanced->cache.valid=0;advanced->reusable=false;advanced->info=CacheInfo();return;
    }
    if(common){finishCache(ok,dt);return;}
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
    if(state_->common && state_->common->ordered && !state_->common->ordered[0].legacy_snapshot)
        return D6_UNSUPPORTED;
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
