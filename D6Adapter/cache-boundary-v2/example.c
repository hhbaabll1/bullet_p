/* Small C11 consumer. Both rows are valid seeds, including the unloaded Y row. */
#include <d6oc/cache.h>
#include <stdio.h>
#include <string.h>
#define REQUIRE(x) do { if(!(x)){fprintf(stderr,"check failed at %d\n",__LINE__);goto done;} } while(0)
int main(int argc,char**argv){
    if(argc!=2)return 2;
    D6XApiV2 api={0};
    D6XOriginalV2 orig={0};
    D6OCCacheV2 cache={0};
    D6XHandle m=0,s=0,w=0;
    D6OWorld cfg={0};D6OBody body={0};D6OJoint joint={0};
    D6OStep step={D6X_ABI_V2,sizeof step,1.f/32,1.f/32,1,0};
    D6OStats stats={0};
    D6OChange force={0};
    int rc=1;
    REQUIRE(!d6x_query(D6X_ABI_V2,sizeof api,&api));
    REQUIRE(!api.open(argv[1],(uint32_t)strlen(argv[1]),&m));
    REQUIRE(!api.acquire(m,D6X_ADVANCED,&s));
    REQUIRE(!api.extension(s,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof orig,&orig));
    REQUIRE(!api.extension(s,D6OC_EXT_CACHE,D6X_ABI_V2,sizeof cache,&cache));
    REQUIRE(!orig.defaults(&cfg,sizeof cfg,&body,sizeof body,&joint,sizeof joint));
    cfg.flags=D6O_WARM|D6O_RESTART|D6O_STORED;cfg.solver_mode=0;
    cfg.gravity=(D6Vec3){0,0,0};
    REQUIRE(!orig.create(s,&cfg,sizeof cfg,&w));
    body.id=1;body.mask=0;body.flags=D6O_NEVER_SLEEP;body.gyro=0;
    REQUIRE(!orig.add_body(w,&body,sizeof body));
    joint.id=11;joint.bodies[1]=body.id;joint.options=D6O_SNAPSHOT|D6O_CACHE;
    joint.desc.axis[0].motion=joint.desc.axis[1].motion=D6_LOCKED;
    REQUIRE(!orig.add_joint(w,&joint,sizeof joint));
    force.id=1;force.version=D6X_ABI_V2;force.size=sizeof force;
    force.action=D6O_FORCE;force.linear.x=8;
    for(int i=0;i<4;++i){
        D6OCHistoryV2 h={0};
        if(i==2)REQUIRE(!cache.discard(w,joint.id));
        REQUIRE(!orig.change(w,&force,sizeof force));
        REQUIRE(!orig.step(w,&step,sizeof step,&stats,sizeof stats));
        REQUIRE(!cache.read(w,joint.id,&h,sizeof h));
        REQUIRE(h.snapshot_valid && h.cache_valid && h.source_count==2);
        REQUIRE(h.admission==(i%2?D6_REUSE_READY:D6_REUSE_NO_HISTORY));
        REQUIRE(h.applied[0]==(i%2?3u:0u) && h.applied[1]==h.applied[0]);
        REQUIRE(h.nonzero[0]==(i%2?1u:0u));
        printf("step %d  admission %d  masks %#x %#x  nonzero %#x %#x\n",
            i+1,h.admission,h.applied[0],h.applied[1],h.nonzero[0],h.nonzero[1]);
    }
    rc=0;
done:
    if(w && orig.destroy(w))rc=1;
    if(s && api.release(s))rc=1;
    if(m && api.close(m))rc=1;
    return rc;
}
