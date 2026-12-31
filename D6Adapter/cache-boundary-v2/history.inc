    // These two operations use the original concrete joint. No replacement
    // solver, writable cache serialization or aliasing of solver memory.
    void discardHistory() {
        if(config.kind!=D6O_D6)throw D6Status(D6_UNSUPPORTED);
        static_cast<Drive&>(raw()).invalidateForceFeedback();
    }
    D6OCHistoryV2 committed(uint64_t total,uint32_t policy,bool fresh) {
        if(config.kind!=D6O_D6)throw D6Status(D6_UNSUPPORTED);
        const Drive& d=static_cast<const Drive&>(raw());
        D6OCHistoryV2 h{};
        h.version=D6X_ABI_V2;h.size=sizeof h;h.id=config.id;
        h.revision=d.getParameterRevision();h.world_substep=total;
        h.world_flags=policy;h.joint_options=config.options;
        h.rows_valid=fresh && d.isEnabled() && !d.isBroken();
        physxbridge::D6ImpulseSnapshot s;
        if(d.tryGetImpulseSnapshot(s)){
            if(uint32_t(s.sourceCount)>D6PREP_MAX_ROWS || uint32_t(s.preparedCount)>D6PREP_MAX_ROWS ||
               s.parameterRevision!=h.revision || s.substep>total)throw D6Status(D6_INTERNAL);
            h.snapshot_valid=1;h.snapshot_substep=s.substep;h.dt=s.dt;
            h.source_count=s.sourceCount;h.prepared_count=s.preparedCount;
            for(int i=0;i<s.sourceCount;++i){
                const auto& e=s.entries[i];
                h.source[i]={e.id.axis,uint32_t(e.id.kind),vec(e.linear0),vec(e.angular0),
                             vec(e.linear1),vec(e.angular1),e.positionImpulse,e.velocityImpulse};
            }
        }
        D6OResult out{};
        cacheReport(d,out);
        if(out.cache_valid){
            h.cache_valid=1;h.cache_substep=out.cache_substep;h.had_history=out.had_history;
            h.admission=out.admission;h.capture=out.capture;h.candidate=out.candidate;
            h.applied[0]=out.position_seed_rows;h.applied[1]=out.velocity_seed_rows;
            if(h.cache_substep>total || (h.snapshot_valid && h.snapshot_substep!=h.cache_substep) ||
               ((h.applied[0]|h.applied[1])>>h.candidate.count))throw D6Status(D6_INTERNAL);
            for(unsigned i=0;i<h.candidate.count;++i){
                if(h.candidate.position[i]!=0)h.nonzero[0]|=h.applied[0]&(1u<<i);
                if(h.candidate.velocity[i]!=0)h.nonzero[1]|=h.applied[1]&(1u<<i);
            }
        }
        return h;
    }
