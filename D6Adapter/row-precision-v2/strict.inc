// Included inside Reference. This is the one opt-in path for single,
// interleaved and two-phase prepared PGS rows. No global SI callback.
static bool strictRow(State& state,btRowProgram& p,btSolverBody& a,btSolverBody& b,
                      const btSolverConstraint& row){
    if(!d6n::environment() || &a==&b || state.jCalls==UINT32_MAX)return false;
    D6JInputV2 x{};
    x.version=D6J_ABI_V2;x.size=sizeof x;
    x.policy=state.jPolicy;x.mode=p.mode;
    x.previous=p.previous;x.rhs=row.m_rhs;x.cfm=row.m_cfm;
    x.inverse_diagonal=row.m_jacDiagABInv;x.lower=row.m_lowerLimit;x.upper=row.m_upperLimit;
    for(int k=0;k<2;++k){
        const auto& body=k?b:a;
        if(body.m_originalBody)x.movable|=1u<<k;
        x.scale[k]=p.scale[k];
        for(int i=0;i<3;++i){
            x.linear[k][i]=(k?row.m_contactNormal2:row.m_contactNormal1)[i];
            x.angular[k][i]=(k?row.m_relpos2CrossNormal:row.m_relpos1CrossNormal)[i];
            x.delta_linear[k][i]=body.getDeltaLinearVelocity()[i];
            x.delta_angular[k][i]=body.getDeltaAngularVelocity()[i];
            x.inv_mass[k][i]=body.internalGetInvMass()[i];
            x.angular_component[k][i]=(k?row.m_angularComponentB:row.m_angularComponentA)[i];
            x.linear_factor[k][i]=body.m_originalBody?body.m_linearFactor[i]:btScalar(1);
            x.angular_factor[k][i]=body.m_originalBody?body.m_angularFactor[i]:btScalar(1);
        }
    }
    D6JResultV2 y;
    const bool capture=state.jCalls<state.jTrace.size();
    if(capture){
        y=D6JResultV2{};
        if(!d6j::evaluate<true>(x,y))return false;
    }else if(!d6j::evaluate<false>(x,y))return false;
    // A binary32 scalar row operates on its local projection of the shared
    // delta. Only publish the change. Never replace unrelated binary64 bits.
    auto publish=[&](double before,double after)->btScalar{
        if(sizeof(btScalar)==8 && state.jPolicy==D6J_SOURCE32){
            const double local=double(float(before));
            if(local!=before)return btScalar(before+(after-local));
        }
        return btScalar(after);
    };
    for(int k=0;k<2;++k){
        auto& body=k?b:a;
        if(!body.m_originalBody)continue;
        for(int i=0;i<3;++i){
            body.internalGetDeltaLinearVelocity()[i]=publish(x.delta_linear[k][i],y.new_linear[k][i]);
            body.internalGetDeltaAngularVelocity()[i]=publish(x.delta_angular[k][i],y.new_angular[k][i]);
        }
    }
    row.m_appliedImpulse=btScalar(y.stored);
    p.variant=D6R_SCALAR;p.residual=btScalar(y.residual);
    if(capture){
        auto& t=state.jTrace[state.jCalls];
        t.version=D6J_ABI_V2;t.size=sizeof t;t.policy=x.policy;
        t.index=state.jCalls;t.call=p.calls;t.row=unsigned(row.m_frictionIndex);
        t.input=x;t.result=y;
    }
    ++state.jCalls;
    return true;
}
