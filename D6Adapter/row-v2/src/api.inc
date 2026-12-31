D6Status chooseStored(H world,uint32_t value) {
    if(value>1)return D6_INVALID;
    return visit(world,[&](Context& c)->D6Status{
        if(c.stored==bool(value))return D6_OK;
        c.collect();
        for(auto& j:c.joints)if(j.second.sweeps>=0){
            if(auto rc=j.second.joint.rowPolicy(value!=0))return rc;
        }
        c.stored=value!=0;
        return D6_OK;
    });
}
D6Status readRows(H world,H joint,D6RTraceV2* out,uint32_t bytes){
    return publish(out,bytes,[&](D6RTraceV2& t){
        return accessJoint(world,joint,[&](Context&,Owned& e)->D6Status{
            bool stored=false;
            if(auto rc=e.joint.rowSample(stored))return rc;
            auto* ext=dynamic_cast<btBackendPreparation*>(e.joint.coordinate());
            if(!ext)return D6_UNSUPPORTED;
            t.version=D6R_ABI_V2;t.size=sizeof t;t.stored=stored;
            for(unsigned i=0;i<D6PREP_MAX_ROWS;++i){
                auto* p=ext->prepared1D(int(i));
                if(!p)break;
                const auto& q=p->program;
                if(!p->ready || q.failed || !q.calls ||
                   q.calls!=unsigned(p->positionCount+p->velocityCount))return D6X_NO_SAMPLE;
                auto& v=t.rows[t.count++];
                v.kernel=q.mode;v.calls=q.calls;v.variant=q.variant;
                v.position_calls=p->positionCount;v.velocity_calls=p->velocityCount;
                v.previous=q.previous;v.total=q.total;
                v.stored_delta=btScalar(q.total-q.previous);v.residual=q.residual;
                v.linear0=q.scale[0];v.linear1=q.scale[1];
            }
            if(!t.count)return D6X_NO_SAMPLE;
            return D6_OK;
        });
    });
}
} // private
D6Status rowTable(uint32_t bytes,void* out) {
    if(!out)return D6_INVALID;
    if(bytes!=sizeof(D6RHostV2))return D6_BUFFER_SIZE;
    if(btRowProgramVersion()!=D6R_ABI_V2)return D6_UNSUPPORTED;
    const D6RHostV2 api={D6R_ABI_V2,bytes,sizeof(D6RTraceV2),sizeof(btScalar),chooseStored,readRows};
    std::memcpy(out,&api,sizeof api);return D6_OK;
}
