D6Status effectiveCreate(H session,H w,const D6XJointV2* d,uint32_t n,uint32_t sweeps,uint32_t mode,H* out){
    if(!out || mode>D6E_NATIVE)return D6_INVALID;
    if(auto rc=check(d,n))return rc;
    if(mode==D6E_NATIVE && (sizeof(btScalar)!=8 || !d6n::environment()))return D6_UNSUPPORTED;
    if(sweeps!=D6E_ORDINARY && sweeps>UINT32_C(0x3ffffffe))return D6X_RANGE;
    auto v=*d;
    if(!d6b::setter(v.desc))return D6_INVALID;
    return createImpl(session,w,&v,n,out,true,sweeps==D6E_ORDINARY?-1:int(sweeps),mode==D6E_NATIVE);
}
D6Status effectiveInfo(H w,H j,D6EInfoV2* out,uint32_t size){
    return publish(out,size,[&](D6EInfoV2& v)->D6Status{
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
            const auto& state=Access::state(e.joint);
            d6::JointInfo info;
            if(auto rc=e.joint.info(info))return rc;
            v.version=D6E_ABI_V2;v.size=sizeof(v);v.backend=backend(info.backend);
            v.mode=state.response64?D6E_NATIVE:D6E_COMPAT;
            v.scalar_bytes=sizeof(btScalar);v.source_bytes=sizeof(float);
            v.prepared=state.sweeps>=0;
            v.pgs_coefficient_bytes=state.response64?sizeof(double):sizeof(float);
            return D6_OK;
        });
    });
}
D6Status effectiveEvaluate(const D6EInputV2* x,uint32_t n,D6EResultV2* out,uint32_t size){
    if(auto rc=check(x,n))return rc;
    if(sizeof(btScalar)!=8 || !d6n::environment())return D6_UNSUPPORTED;
    return publish(out,size,[&](D6EResultV2& v)->D6Status{
        return d6e::evaluate(*x,v)?D6_OK:D6_INVALID;
    });
}
