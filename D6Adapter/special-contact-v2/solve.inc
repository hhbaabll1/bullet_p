    // Operate on the actual TGS working angular velocities, before endpoint
    // validation/publication. Use each point's current lambda, never a patch sum.
    if(d6s::active)if(auto* pair=d6s::active->find(this)){
        auto& info=d6s::active->info;
        for(auto& t:pair->rows){
            const btScalar cap=t.mu*btMin(btScalar(1),normals[t.normal]);
            const btScalar speed=t.j[0].dot(angular[0])-t.j[1].dot(angular[1]);
            const btScalar m=m_frictionScale*t.inverse;
            const btScalar candidate=t.lambda+(t.target-speed)*m;
            if(!btConstraintScalarFinite(candidate)||!btConstraintScalarFinite(cap))d6s::reject(D6S_OVERFLOW);
            const btScalar value=btClamped(candidate,-cap,cap);
            const btScalar change=value-t.lambda;
            angular[0]+=t.j[0]*(change*m_inertiaScale[0]);
            angular[1]-=t.j[1]*(change*m_inertiaScale[1]);
            if(errors && m!=0)errors->add(change,m);
            t.lambda=value;
            ++info.updates;
            auto& peak=t.spin?info.peak_spin:info.peak_roll;
            if(double(btFabs(value))>peak)peak=double(btFabs(value));
            if(double(cap)>info.peak_bound)info.peak_bound=double(cap);
        }
    }
