D6Status configureHistory(H w,H j,const D6COptionsV2* cfg,uint32_t size) {
    if(!cfg)return D6_INVALID;
    if(size!=sizeof *cfg || cfg->size!=size)return D6_BUFFER_SIZE;
    if(cfg->version!=D6C_ABI_V2)return D6_ABI_MISMATCH;
    const auto flags=cfg->flags;
    constexpr unsigned mask=((D6_REUSE_ANISOTROPIC_ROLLING_FRICTION<<1)-1u) &
        ~(D6_REUSE_SINGLE_STAGE|D6_REUSE_RESTART_VELOCITY|D6_REUSE_WARM_START|D6_REUSE_STORED_DELTA);
    if((flags&~7u) || ((flags&D6C_APPLY)&&!(flags&D6C_CACHE)) || (cfg->reuse_flags&~mask))
        return D6_INVALID;
    return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
        return e.joint.cachePolicy(j,*cfg,e.projection);
    });
}
D6Status historyReport(H w,H j,D6CReportV2* t,uint32_t size) {
    return publish(t,size,[&](D6CReportV2& value){
        return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.readCache(&value,nullptr);});
    });
}
D6Status historySnapshot(H w,H j,D6CSnapshotV2* t,uint32_t size) {
    return publish(t,size,[&](D6CSnapshotV2& value){
        return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.readCache(nullptr,&value);});
    });
}
D6Status historyClear(H w,H j) {
    return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.clearCacheHistory();});
}
} // private
D6Status historyTable(uint32_t size,void* out) {
    if(!out)return D6_INVALID;
    if(size!=sizeof(D6CHostV2))return D6_BUFFER_SIZE;
    if(btCacheVersion()!=D6C_ABI_V2)return D6_UNSUPPORTED;
    const D6CHostV2 api={D6C_ABI_V2,size,sizeof(D6COptionsV2),sizeof(D6CReportV2),
        sizeof(D6CSnapshotV2),sizeof(btScalar),configureHistory,historyReport,historySnapshot,historyClear};
    std::memcpy(out,&api,sizeof api);return D6_OK;
}
