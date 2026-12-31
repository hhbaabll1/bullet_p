    // Optional preparation lifetime belongs to the typed joint. An old
    // session allocates nothing here and still follows its original path.
    std::vector<btPrepared1D> prepared;
    btPrepared1D* prepared1D(int i) override {
        return i>=0 && size_t(i)<prepared.size()?&prepared[size_t(i)]:nullptr;
    }
    D6Status beginPreparation() {
        prepared.clear();
        if(s.sweeps<0 || !s.diag.hasLastBatch)return D6_OK;
        if(!s.advanced || !s.advanced->valid)return D6_HOST_REJECTED;
        if(s.preparedRoute==Backend::PGS && s.sweeps && s.sweeps>=s.world->getSolverInfo().m_numIterations)
            return D6_INVALID;
        const auto& plan=s.advanced->plan;
        if(int(plan.active.count)!=m_prepared.m_rows.size())return D6_HOST_REJECTED;
        prepared.resize(plan.active.count);
        // The common adapter has already built both anchor points. Only
        // linear locks use the correction on A; limits/drives use B's anchor.
        const auto& cb=m_prepared.m_anchorB;
        for(unsigned i=0;i<plan.active.count;++i) {
            auto& v=prepared[i];
            v.positionSweeps=s.sweeps;
            v.arm[0]=cb-vec(s.latest.body[0].p);
            v.arm[1]=cb-vec(s.latest.body[1].p);
            v.correction[0]=m_prepared.m_anchorA-cb;
            for(unsigned j=0;j<plan.source.count;++j) {
                const btScalar w=plan.weights[i][j];
                if(!w)continue;
                const auto& r=plan.source.rows[j];
                if(r.flags&D6_ANGULAR) {
                    v.spin[0]+=w*vec(r.angular0);
                    v.spin[1]-=w*vec(r.angular1);
                } else if(r.kind==D6_ROW_LINEAR_LOCK) {
                    v.locked[0]+=w*vec(r.linear0);
                    v.locked[1]-=w*vec(r.linear1);
                }
            }
            for(unsigned side=0;side<2;++side)
                for(auto* a:{&v.arm[side],&v.locked[side],&v.correction[side],&v.spin[side]})
                    for(int k=0;k<3;++k) if(!std::isfinite((*a)[k]))return D6_INVALID;
        }
        return D6_OK;
    }
