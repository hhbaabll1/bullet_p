// Compiled in the host binding. Own only live provenance and phase history.
// All row algebra, certification, QR and clamping stay in the pinned provider.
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
        *report=c.report;
    }
    if(snapshot){
        if(!c.sampled)return D6X_NO_SAMPLE;
        snapshot->version=D6C_ABI_V2;snapshot->size=sizeof *snapshot;
        snapshot->context=c.report.context;snapshot->plan=s.advanced->plan;snapshot->map=c.snapshot;
    }
    return D6_OK;
}
void Joint::State::dropCache(D6ReuseResult why) {
    if(!common)return;
    auto& c=*common;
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
    const bool request=(c.options.flags&D6C_APPLY)!=0;
    auto& x=d.context;
    x.version=D6PREP_ABI_V1;x.size=sizeof x;
    x.owner=c.token;x.epoch=c.epoch;x.revision=diag.revision;x.substep=c.substep;
    x.dt=detail::narrow(duration);
    // V1 encodes a single sweep family as the sole velocity total. A
    // position-only interleaved budget retains a separate position total.
    x.position_iterations=btMax(1u,e.positions);x.velocity_iterations=btMax(1u,e.velocities);
    x.flags=c.options.reuse_flags;
    if(e.single)x.flags|=D6_REUSE_SINGLE_STAGE;
    if(request)x.flags|=D6_REUSE_WARM_START;
    if(rowStored && !tgs)x.flags|=D6_REUSE_STORED_DELTA;
    v.context=x;
    const auto signature=unsigned(d.route)|(d.native_float<<4)|(d.cpu<<5)|
        (unsigned(e.groupScaled)<<6)|(unsigned(e.single)<<7)|
        (unsigned(!e.velocities)<<8);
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
    const bool enabled=c.options.flags&D6C_CACHE;
    if(!enabled || c.exhausted)d.admission=D6_REUSE_NO_HISTORY;
    else if(!v.cache.valid){
        if(v.plan.mode>=D6_PRE_ORTHOGONAL && !(x.flags&D6_REUSE_ALLOW_MIXED))
            d.admission=D6_REUSE_UNSUPPORTED_PREPROCESSING;
    }
    else if(pose)d.admission=D6_REUSE_EXTERNAL_POSE_CHANGED;
    else if(changed)d.admission=D6_REUSE_MASS_CHANGED;
    else if(duration!=c.lastDt)d.admission=D6_REUSE_TIME_STEP_CHANGED;
    else if(c.signature!=signature || c.solverMode!=mode || c.fpMode!=detail::fpMode())
        d.admission=D6_REUSE_SOLVER_POLICY_CHANGED;
    else if(request && (((e.groupScaled || v.plan.active.mass_scale.linear0!=1 || v.plan.active.mass_scale.linear1!=1 ||
                           v.plan.active.mass_scale.angular0!=1 || v.plan.active.mass_scale.angular1!=1) && !(x.flags&D6_REUSE_ALLOW_SCALED)) ||
             (kinematic && !(x.flags&D6_REUSE_KINEMATIC_ANCHORS))))
        d.admission=D6_REUSE_SOLVER_POLICY_CHANGED;
    else d.admission=session.policy()->reuse.predict(&v.cache,&v.plan,&x,&d.candidate);
    c.lastDt=duration;c.solverMode=mode;c.signature=signature;c.fpMode=detail::fpMode();
    c.reason=D6_REUSE_NO_HISTORY;
    if(d.admission!=D6_REUSE_READY)return;
    auto* ext=dynamic_cast<btBackendPreparation*>(owner());
    if(!ext || d.candidate.count!=d.active_count){d.admission=D6_REUSE_TOPOLOGY_CHANGED;return;}
    // Validate the whole set before exposing the first total. The physical
    // bounds can be tighter than shader bounds, e.g. a breaking threshold.
    btScalar checked[D6PREP_MAX_ROWS]{};
    for(unsigned i=0;i<d.active_count;++i){
        const auto* q=ext->prepared1D(int(i));
        if(!q || !q->ready || !(q->response>0) || !(q->lower<=q->upper)){
            d.admission=D6_REUSE_INVALID_INPUT;return;
        }
        const auto value=btScalar(e.single?d.candidate.velocity[i]:d.candidate.position[i]);
        if(!std::isfinite(value)){d.admission=D6_REUSE_INVALID_INPUT;return;}
        const auto actual=btClamped(value,q->lower,q->upper);
        if(actual!=value)d.clamped_rows|=1u<<i;
        checked[i]=actual;
    }
    if(request)for(unsigned i=0;i<d.active_count;++i)d.seed[i]=checked[i];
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
    if(d.admission!=D6_REUSE_READY || !(c.options.flags&D6C_APPLY))return false;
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
    if(c.projection.project(&v.plan,sizeof v.plan,&data,sizeof data,&c.snapshot,sizeof c.snapshot)!=D6_OK){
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
    for(int i=0;i<2;++i)v.after[i]=poseOf(ends[i]);
}
