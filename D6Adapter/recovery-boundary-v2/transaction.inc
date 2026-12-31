// The guard spans the complete public drive() including observation and
// phase-specific admission. A non-entered request cannot evict a warm cache.
template<class F>D6Status recover(Context& c,bool full,F run){
    if(d6lr::current)return D6_BUSY;
    Image image;
    if(auto rc=image.capture(c,!full))return rc;
    d6lr::Attempt attempt(&c.world,&c.world.getContactRouting());
    struct Guard {
        const btPhysXTgsDynamicsWorld* parent=btTwo::protectedWorld;
        Guard(d6lr::Attempt& a){btTwo::protectedWorld=a.world;d6lr::current=&a;}
        ~Guard(){d6lr::current=nullptr;btTwo::protectedWorld=parent;}
    } guard(attempt);
    D6Status rc=D6_INTERNAL;
    try{rc=run();}catch(...){rc=D6_INTERNAL;}
    if(rc==D6_OK){c.life.committed+=attempt.count;return D6_OK;}
    if(!attempt.entered)return rc;
    bool ok=false;
    try{
        // Never replay into a topology which the application replaced.
        if(image.matches(c)){
            if(attempt.scene)attempt.scene();
            if(attempt.actors)attempt.actors();
            ok=image.resume(c);
        }
    }catch(...){ok=false;}
    if(!ok){++c.life.failed;c.quarantined=true;return D6_INTERNAL;}
    c.life.rolled_back+=attempt.count;
    return rc;
}
template<class F>D6Status protectedStep(Context& c,F run){
    if(!c.life.active)return run();
    auto execute=[&]()->D6Status {
        auto* a=d6lr::current;
        if(!a || a->world!=&c.world)return D6_INTERNAL;
        ++a->count;
        return run();
    };
    if(c.whole)return execute();
    return recover(c,false,execute);
}
extern "C" D6Status d6r_protect(H w,uint32_t mode){
    if(mode>D6LR_REQUEST)return D6_INVALID;
    return visit(w,[&](Context& c)->D6Status {
        if(c.quarantined)return D6_INTERNAL;
        c.whole=mode==D6LR_REQUEST;
        c.life.active=mode!=D6LR_OFF;
        return D6_OK;
    });
}
extern "C" D6Status d6lr_query(uint32_t v,uint32_t bytes,D6LRHostV2* out){
    if(!out)return D6_INVALID;
    if(v!=D6LR_ABI_V2)return D6_ABI_MISMATCH;
    if(bytes!=sizeof(*out))return D6_BUFFER_SIZE;
    *out={v,bytes,d6r_protect,[](H w,uint32_t* mode)->D6Status {
        if(!mode)return D6_INVALID;
        return visit(w,[&](Context& c)->D6Status {
            *mode=c.whole?uint32_t(D6LR_REQUEST):c.life.active;
            return D6_OK;
        });
    },restoreMapped};
    return D6_OK;
}
