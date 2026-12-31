    bool groupScaled1D() const override {
        if(s.sweeps<0 || !s.latched || s.preparedRoute!=Backend::PGS || !s.advanced ||
           !s.advanced->valid || isBroken())return false;
        const auto& m=s.advanced->plan.active.mass_scale;
        return m.linear0!=1 || m.linear1!=1 || m.angular0!=1 || m.angular1!=1;
    }
    static btScalar updateRow(btRowProgram& p,btSequentialImpulseConstraintSolver& si,
                              btSolverBody& a,btSolverBody& b,const btSolverConstraint& row) {
        auto& state=*static_cast<State*>(p.owner);
        if(p.failed || state.diag.lastStatus!=D6_OK)return 0;
        p.mode=p.groupScaled?D6R_SCALED:(state.rowStored?D6R_STORED:D6R_NATIVE);
        p.variant=p.groupScaled?unsigned(D6R_SCALAR):d6r::variant(si);
        p.previous=btScalar(row.m_appliedImpulse);
        const auto al=a.getDeltaLinearVelocity(),aa=a.getDeltaAngularVelocity();
        const auto bl=b.getDeltaLinearVelocity(),ba=b.getDeltaAngularVelocity();
        auto finite=[](const btVector3& v){
            return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
        };
        auto reject=[&](){
            row.m_appliedImpulse=p.previous;
            a.internalGetDeltaLinearVelocity()=al;a.internalGetDeltaAngularVelocity()=aa;
            b.internalGetDeltaLinearVelocity()=bl;b.internalGetDeltaAngularVelocity()=ba;
            p.failed=true;
            state.diag.lastStatus=D6_HOST_REJECTED;
            return btScalar(0);
        };
        if(!(row.m_jacDiagABInv>0) || !std::isfinite(row.m_jacDiagABInv) ||
           !std::isfinite(row.m_rhs) || !std::isfinite(p.previous) ||
           !std::isfinite(row.m_cfm) || !(row.m_lowerLimit<=row.m_upperLimit))return reject();
        try {
            p.residual=d6r::apply(si,a,b,row,int(p.mode),p.scale[0],p.scale[1]);
        } catch(...) {return reject();}
        p.total=btScalar(row.m_appliedImpulse);
        if(!std::isfinite(p.residual) || !std::isfinite(p.total) ||
           p.total<row.m_lowerLimit || p.total>row.m_upperLimit ||
           !finite(a.getDeltaLinearVelocity()) || !finite(a.getDeltaAngularVelocity()) ||
           !finite(b.getDeltaLinearVelocity()) || !finite(b.getDeltaAngularVelocity()))
            return reject();
        ++p.calls;
        return p.residual;
    }
