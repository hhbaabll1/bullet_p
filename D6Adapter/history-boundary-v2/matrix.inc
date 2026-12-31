    Record rec;
    bool active=false;
    int prior=0;
    void seal(bool done){
        if(!active)return;
        auto& e=rec.e;
        e.fallback=unsigned(getNumFallbacks()-prior);
        e.route=!done?D6HF_NONE:e.fallback?(e.scaled?D6HF_SCALED_SI:D6HF_SI):D6HF_MATRIX;
        if(!done){e.accepted=0;e.reason=D6HF_ABORTED;rec.rows.clear();}
        if(done && !rec.rows.empty()){
            // Position is observed after refreshPhase (lambda unchanged).
            // Velocity is observed before the solver body pool is released.
            for(unsigned i=0;i<rec.rows.size();++i){
                rec.rows[i].applied=m_allConstraintPtrArray[i]->m_appliedImpulse;
                if(e.split)rec.rows[i].split_applied=m_allConstraintPtrArray[i]->m_appliedPushImpulse;
            }
            e.rows_valid=1;
        }
        active=false;obs.journal.publish(rec,obs.image[e.phase],done);
    }
    btScalar solveGroupCacheFriendlyIterations(btCollisionObject** bodies,int nb,btPersistentManifold** manifolds,
        int nm,btTypedConstraint** joints,int nj,const btContactSolverInfo& info,btIDebugDraw* draw) override {
        if(m_allConstraintPtrArray.size())++obs.journal.group;
        try{
            const auto rc=physxbridge::TwoPhaseMLCP::solveGroupCacheFriendlyIterations(
                bodies,nb,manifolds,nm,joints,nj,info,draw);
            seal(true);return rc;
        }catch(...){seal(false);throw;}
    }
    bool solveMLCP(const btContactSolverInfo& info) override {
        seal(true);
        const unsigned k=m_velocityPhase?D6H_VELOCITY:D6H_POSITION;
        obs.phase=k;
        auto& p=obs.trace.phase[k];
        const auto calls=p.calls,failed=p.failed;
        p={};p.calls=calls;p.failed=failed;p.full_rows=m_A.rows();
        auto& m=obs.image[k][D6H_ORIGINAL];
        obs.image[k][D6H_BACKEND].n=0;
        if(obs.opt.capture)try{m.begin(m_A,m_b,m_x,m_lo,m_hi,m_limitDependencies);}catch(const std::bad_alloc&){m.n=0;}
        if(!m_allConstraintPtrArray.size())return physxbridge::TwoPhaseMLCPBase::solveMLCP(info);
        rec=Record{};auto& e=rec.e;
        auto& j=obs.journal;
        j.open(e,k,m_bridgeGroup,m_massScaled,info.m_numIterations,p.full_rows);
        prior=getNumFallbacks();active=true;obs.live=&rec;e.split=info.m_splitImpulse;
        auto before=getReductionStatistics();
        if(obs.opt.capture && !j.result.dropped && j.data.size()<D6HF_RECORD_LIMIT && p.full_rows<=j.rowBudget)try{
            j.rowBudget-=p.full_rows;rec.rows.resize(p.full_rows);
            const void* last=nullptr;
            int local=-1;
            for(unsigned i=0;i<p.full_rows;++i){
                const auto* owner=m_allConstraintPtrArray[i]->m_originalContactPoint;
                local=(owner && last==owner)?local+1:0;last=owner;
                auto q=j.owners.find(owner);
                rec.rows[i]={D6HF_ABI_V2,sizeof(D6HFRow),q==j.owners.end()?0:q->second,
                    q==j.owners.end()?-1:local,m_x[i],m_x[i],0,
                    e.split?m_xSplit[i]:0,0,0};
            }
        }catch(const std::bad_alloc&){rec.rows.clear();}
        auto count=[&](){
            obs.live=nullptr;
            const auto& after=getReductionStatistics();
            e.removed=after.pairsRemoved-before.pairsRemoved;
            e.rejected=after.rejectedCandidates-before.rejectedCandidates;
            e.calls=p.calls-calls;e.failed=p.failed-failed;e.backend_rows=p.backend_rows;
        };
        bool ok;
        try{ok=physxbridge::TwoPhaseMLCPBase::solveMLCP(info);}
        catch(...){count();throw;}
        count();
        if(obs.opt.capture)m.end(m_x);
        for(unsigned i=0;i<rec.rows.size();++i){
            rec.rows[i].proposed=m_x[i];
            if(e.split)rec.rows[i].split_proposed=m_xSplit[i];
        }
        e.accepted=ok;
        e.reason=ok?D6HF_ACCEPTED:e.rejected?D6HF_REJECTED:e.failed?D6HF_BACKEND_FAILED:D6HF_REDUCTION_FAILED;
        p.valid=ok && p.backend_rows>0;
        return ok;
    }
