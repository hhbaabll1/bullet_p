D6Status configureHistory(H w,H j,const D6COptionsV2* o,uint32_t n){
    return cacheMode(w,j,o,n,false);
}
D6Status configureWide(H w,H j,const D6COptionsV2* o,uint32_t n){
    return cacheMode(w,j,o,n,true);
}
D6Status readWide(H w,H j,D6WTraceV2* out,uint32_t size){
    return publish(out,size,[&](D6WTraceV2& t)->D6Status{
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
            const auto& s=Access::state(e.joint);
            if(!s.common || !s.common->ordered)return D6_UNSUPPORTED;
            const auto& c=*s.common;
            if(!c.published && !c.sampled)return D6X_NO_SAMPLE;
            if(auto rc=e.joint.readCache(nullptr,nullptr))return rc;
            t=c.ordered[0];t.admission=c.report.admission;t.capture=c.report.capture;
            t.position_seed_rows=c.report.position_seed_rows;
            t.velocity_seed_rows=c.report.velocity_seed_rows;
            return D6_OK;
        });
    });
}
D6Status replayWide(H session,const D6WReplayV2* a,uint32_t n,D6WTraceV2* out,uint32_t bytes,D6ReuseResult* why)try{
    if(!why || !a || !out)return D6_INVALID;
    if(auto rc=check(a,n))return rc;
    if(bytes!=sizeof *out)return D6_BUFFER_SIZE;
    if(!d6j::policy(a->policy) || a->reserved || !d6w::narrowable(a->dt) || !(a->dt>0) ||
       float(a->dt)!=a->next_context.dt)return D6_INVALID;
    if((sizeof(btScalar)==4 && d6w::wide(a->policy)) || !d6n::environment())return D6_UNSUPPORTED;
    Lease active;
    d6::Session s;
    if(auto rc=impl::pin(session,s))return rc;
    active.session=session;
    if(!s.policy())return D6_UNSUPPORTED;
    const auto& api=s.policy()->reuse;
    D6WTraceV2 t{};
    d6w::reset(t,a->policy,a->dt);
    D6PResultV2 data{};
    const bool single=a->old_context.flags&D6_REUSE_SINGLE_STAGE;
    const auto phases=a->total.phases;
    const bool valid=a->total.count==0?phases==0:
        single?phases==D6P_SINGLE:(phases==D6P_POSITION || phases==(D6P_POSITION|D6P_VELOCITY));
    if(!valid || !d6w::project(d6::ProviderAccess::projection(s),a->before,a->total,data,t)){
        *why=D6_REUSE_INVALID_INPUT;return D6_OK;
    }
    D6CacheV1 prev{};
    *why=api.capture(&a->before,&a->old_context,single?nullptr:data.active[1],
        data.active[single?0:((phases&D6P_VELOCITY)?2:1)],a->total.count,&prev);
    if(*why!=D6_REUSE_READY)return D6_OK;
    D6CandidateV1 meta{};
    *why=d6w::predict(api,prev,a->after,a->next_context,t,meta,t);
    if(*why==D6_REUSE_READY){
        t.capture=t.admission=D6_REUSE_READY;
        *out=t;
    }
    return D6_OK;
}catch(...){return D6_INTERNAL;}
