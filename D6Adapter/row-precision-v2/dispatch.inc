D6Status jCreate(H session,H w,const D6XJointV2* d,uint32_t n,uint32_t sweeps,uint32_t policy,H* out){
    if(!out || !d6j::policy(policy))return D6_INVALID;
    if(auto rc=check(d,n))return rc;
    if((policy!=D6J_SOURCE32 && sizeof(btScalar)!=8) || !d6n::environment())return D6_UNSUPPORTED;
    if(sweeps>UINT32_C(0xfffffe))return D6X_RANGE;
    auto v=*d;
    if(!d6b::setter(v.desc))return D6_INVALID;
    return createImpl(session,w,&v,n,out,true,int(sweeps),policy==D6J_HOST64,policy);
}
D6Status jInfo(H w,H j,D6JInfoV2* out,uint32_t size){
    return publish(out,size,[&](D6JInfoV2& v)->D6Status{
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
            const auto& s=Access::state(e.joint);
            if(!s.jPolicy)return D6_UNSUPPORTED;
            d6::JointInfo info;
            if(auto rc=e.joint.info(info))return rc;
            v.version=D6J_ABI_V2;v.size=sizeof v;v.policy=s.jPolicy;v.backend=backend(info.backend);
            v.host_bytes=sizeof(btScalar);v.coefficient_bytes=s.response64?8:4;
            v.row_bytes=s.jPolicy==D6J_SOURCE32?4:8;
            v.capacity=uint32_t(s.jTrace.size());
            return D6_OK;
        });
    });
}
D6Status jEvaluate(const D6JInputV2* x,uint32_t n,D6JResultV2* out,uint32_t size){
    if(auto rc=check(x,n))return rc;
    if(!d6j::policy(x->policy) || x->mode<D6R_NATIVE || x->mode>D6R_SCALED || x->movable>3)return D6_INVALID;
    if((x->policy!=D6J_SOURCE32 && sizeof(btScalar)!=8) || !d6n::environment())return D6_UNSUPPORTED;
    return publish(out,size,[&](D6JResultV2& v)->D6Status{
        return d6j::evaluate<true>(*x,v)?D6_OK:D6_INVALID;
    });
}
D6Status jCapture(H w,H j,uint32_t capacity){
    if(capacity>D6J_MAX_TRACE)return D6_CAPACITY;
    return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
        auto& s=Access::state(e.joint);
        if(!s.jPolicy)return D6_UNSUPPORTED;
        std::vector<D6JSampleV2> next(capacity);
        s.jTrace.swap(next);
        s.jCalls=0;
        return D6_OK;
    });
}
D6Status jRead(H w,H j,uint32_t index,D6JSampleV2* out,uint32_t size){
    return publish(out,size,[&](D6JSampleV2& v)->D6Status{
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
            const auto& s=Access::state(e.joint);
            if(!s.jPolicy)return D6_UNSUPPORTED;
            if(!s.rowSample || !s.jCalls || s.jTrace.empty())return D6X_NO_SAMPLE;
            const unsigned recorded=std::min<unsigned>(s.jCalls,unsigned(s.jTrace.size()));
            if(index>=recorded)return D6_CAPACITY;
            v=s.jTrace[index];v.recorded=recorded;v.total=s.jCalls;
            return D6_OK;
        });
    });
}
