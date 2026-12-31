// Additional value-only table. Uses the original owner-thread checks and
// staged publication. No lifetime-sensitive Bullet pointers leave the host.
D6Status sampleBuild(H w,H j,uint32_t kind,D6BSampleV2* out,uint32_t n) {
    return publish(out,n,[&](D6BSampleV2& x){
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status {
            d6::JointInfo i;
            if(auto rc=e.joint.info(i))return rc;
            x.version=D6X_ABI_V2;x.size=sizeof(x);x.id=i.id;x.revision=i.revision;
            if(kind==D6X_PREVIEW)return e.joint.preview(x.input,x.batch);
            if(kind==D6X_LAST_BATCH)return e.joint.lastPrepared(x.input,x.batch);
            return D6_INVALID;
        });
    });
}
D6Status createSource(H s,H w,const D6XJointV2* d,uint32_t n,H* out){
    if(!out)return D6_INVALID;
    if(auto rc=check(d,n))return rc;
    auto v=*d;
    if(!d6b::setter(v.desc))return D6_INVALID;
    return createImpl(s,w,&v,n,out,true);
}
D6Status setPair(H w,H j,const D6BPairV2* in,uint32_t n) {
    if(!in)return D6_INVALID;
    if(n!=sizeof(*in)||in->size!=sizeof(*in))return D6_BUFFER_SIZE;
    if(in->version!=D6X_ABI_V2)return D6_ABI_MISMATCH;
    return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.setSourcePair(in->body);});
}
D6Status getPair(H w,H j,D6BPairV2* out,uint32_t n) {
    return publish(out,n,[&](D6BPairV2& x){
        return accessJoint(w,j,[&](Context&,Owned& e){
            x.version=D6X_ABI_V2;x.size=sizeof(x);
            return e.joint.sourcePair(x.body);
        });
    });
}
D6Status relativeSeed(H w,H j,const D6Quat* q,uint32_t n){
    if(!q)return D6_INVALID;
    if(n!=sizeof(*q))return D6_BUFFER_SIZE;
    return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
        if(e.joint.sourceMode())return D6_UNSUPPORTED;
        return e.joint.resetContinuity(q);
    });
}
