bool applyPreparedSeed(const btRowProgram& p,const btSolverConstraint& r,
                       btSolverBody& a,btSolverBody& b,btScalar seed) const override {
    const auto& state=*static_cast<const State*>(p.owner);
    if(!state.common || !state.common->ordered || state.jPolicy!=D6J_SOURCE32 ||
       sizeof(btScalar)==4)return false;
    if(!d6n::environment() || double(float(seed))!=seed)throw std::runtime_error("unrepresentable PGS seed");
    // The SI batch already stages both solver bodies. Publish local changes
    // only. Never round unrelated deltas from another row or overwrite them.
    for(int k=0;k<2;++k){
        auto& body=k?b:a;
        if(!body.m_originalBody)continue;
        auto& l=body.internalGetDeltaLinearVelocity();
        auto& w=body.internalGetDeltaAngularVelocity();
        const auto& normal=k?r.m_contactNormal2:r.m_contactNormal1;
        const auto& angular=k?r.m_angularComponentB:r.m_angularComponentA;
        auto fp=[](btScalar x){return d6j::value<float>(x);};
        auto add=[&](btScalar& v,float delta){
            const float local=fp(v),sum=local+delta;
            const btScalar z=(v==local)?btScalar(sum):v+(double(sum)-double(local));
            if(!std::isfinite(z))throw std::runtime_error("PGS seed delta overflow");
            v=z;
        };
        for(int i=0;i<3;++i){
            const float response=(fp(normal[i])*fp(body.internalGetInvMass()[i]))*fp(p.scale[k]);
            add(l[i],(response*float(seed))*fp(body.m_linearFactor[i]));
            add(w[i],fp(angular[i])*(float(seed)*fp(body.m_angularFactor[i])));
        }
    }
    return true;
}
