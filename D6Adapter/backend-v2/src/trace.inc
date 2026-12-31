D6Status createPrepared(H session,H w,const D6XJointV2* d,uint32_t n,uint32_t sweeps,H* out) {
    if(!out)return D6_INVALID;
    if(auto rc=check(d,n))return rc;
    if(sweeps>uint32_t(std::numeric_limits<int>::max()))return D6X_RANGE;
    auto v=*d;
    if(!d6b::setter(v.desc))return D6_INVALID;
    return createImpl(session,w,&v,n,out,true,int(sweeps));
}

D6Status publishDetails(D6KTraceV2& t,Owned& e,const D6PTraceV2& map) {
    auto* ext=dynamic_cast<btBackendPreparation*>(e.joint.coordinate());
    if(!ext)return D6_UNSUPPORTED;
    t.map=map;
    for(unsigned i=0;i<map.plan.active.count;++i) {
        const auto* p=ext->prepared1D(int(i));
        if(!p || !p->ready)return D6X_NO_SAMPLE;
        auto& a=t.rows[i];
        a.slot=map.result.active_to_backend[i];
        a.ready=p->ready;a.position_count=p->positionCount;a.velocity_count=p->velocityCount;
        a.dt=p->dt;a.h=p->h;a.response=p->response;
        a.initial_speed=p->initialSpeed;a.kinematic_speed=p->kinematicSpeed;
        a.target_velocity=p->targetVelocity;a.initial_bias=p->initialBias;
        a.bias_scale=p->biasScale;a.max_bias=p->maxBias;a.velocity_multiplier=p->velocityMultiplier;
        a.lower=p->lower;a.upper=p->upper;a.inverse_diagonal=p->inverseDiagonal;
        a.cfm=p->cfm;a.position_rhs=p->positionRhs;a.velocity_rhs=p->velocityRhs;
        a.last_position_rhs=p->lastPositionRhs;a.last_velocity_rhs=p->lastVelocityRhs;
        a.position_impulse=p->positionImpulse;a.velocity_impulse=p->velocityImpulse;
        for(int side=0;side<2;++side)for(int k=0;k<3;++k) {
            a.arm[side][k]=p->arm[side][k];a.correction[side][k]=p->correction[side][k];
            a.locked[side][k]=p->locked[side][k];a.spin[side][k]=p->spin[side][k];
        }
    }
    return D6_OK;
}
