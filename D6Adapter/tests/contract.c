#include <d6adapter/prep.h>
#include <dlfcn.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#define CHECK(e) do { if (!(e)) {fprintf(stderr,"%d: %s\n",__LINE__,#e);return 1;} } while (0)

int main(int argc,char** argv) {
    CHECK(argc==2);
    void* handle=dlopen(argv[1],RTLD_LOCAL|RTLD_NOW);
    CHECK(handle);
    D6QueryFn query=(D6QueryFn)dlsym(handle,D6PREP_ENTRY);
    CHECK(query);
    D6PrepApiV1 api,unchanged;
    memset(&api,0x6b,sizeof api);
    memcpy(&unchanged,&api,sizeof api);
    CHECK(query(D6PREP_ABI_V1,sizeof api,NULL)==D6_INVALID);
    CHECK(query(0,sizeof api,&api)==D6_ABI_MISMATCH);
    CHECK(query(D6PREP_ABI_V1,sizeof api-1,&api)==D6_BUFFER_SIZE);
    CHECK(query(D6PREP_ABI_V1,sizeof api+1,&api)==D6_BUFFER_SIZE);
    CHECK(memcmp(&unchanged,&api,sizeof api)==0);
    CHECK(query(D6PREP_ABI_V1,sizeof api,&api)==D6_OK);
    CHECK(api.input_bytes==sizeof(D6InputV1) && api.row_bytes==sizeof(D6RowV1));
    CHECK(api.version==D6PREP_ABI_V1 && api.size==sizeof api && api.batch_bytes==sizeof(D6BatchV1));
    CHECK(api.scalar_bytes==4 && api.max_rows==20 && api.prepare && api.defaults);
    D6InputV1 x;
    CHECK(api.defaults(NULL,sizeof x)==D6_INVALID);
    CHECK(api.defaults(&x,sizeof x-1)==D6_BUFFER_SIZE);
    CHECK(api.defaults(&x,sizeof x)==D6_OK);
    CHECK(x.desc.axis[0].motion==D6_FREE && x.desc.angular_locked==0);
    struct Guard { uint64_t before; D6BatchV1 batch; uint64_t after; } dst,original;
    memset(&dst,0x5a,sizeof dst);
    memcpy(&original,&dst,sizeof dst);
#define PREP(cap) api.prepare(&x,sizeof x,&dst.batch,sizeof dst.batch,(cap))
    CHECK(api.prepare(NULL,sizeof x,&dst.batch,sizeof dst.batch,20)==D6_INVALID);
    CHECK(api.prepare(&x,sizeof x,NULL,sizeof dst.batch,20)==D6_INVALID);
    CHECK(api.prepare(&x,sizeof x-1,&dst.batch,sizeof dst.batch,20)==D6_BUFFER_SIZE);
    CHECK(api.prepare(&x,sizeof x,&dst.batch,sizeof dst.batch-1,20)==D6_BUFFER_SIZE);
    x.size--;
    CHECK(PREP(20)==D6_BUFFER_SIZE);
    x.size++;
    x.version++;
    CHECK(PREP(20)==D6_ABI_MISMATCH);
    x.version--;
    x.desc.axis[1].motion=3;
    CHECK(PREP(20)==D6_INVALID);
    x.desc.axis[1].motion=D6_LOCKED;
    x.desc.cone_enabled=2;
    CHECK(PREP(20)==D6_INVALID);
    x.desc.cone_enabled=1;
    x.body[1].p.x=NAN;
    CHECK(PREP(20)==D6_INVALID);
    x.body[1].p.x=0;
    x.desc.mass_scale.angular1=-1;
    CHECK(PREP(20)==D6_SOURCE_REJECTED);
    x.desc.mass_scale.angular1=1;
    CHECK(PREP(21)==D6_CAPACITY);
    CHECK(PREP(0)==D6_CAPACITY);
    CHECK(memcmp(&original,&dst,sizeof dst)==0);
    CHECK(PREP(1)==D6_OK && dst.batch.count==1 && dst.batch.rows[0].kind==D6_ROW_LINEAR_LOCK);
    CHECK(dst.before==original.before && dst.after==original.after);
    CHECK(api.defaults(&x,sizeof x)==D6_OK);
    CHECK(PREP(0)==D6_OK && dst.batch.count==0);
    printf("C ABI %08x table=%zu input=%zu row=%zu batch=%zu sha=%s\n",
        api.version,sizeof api,sizeof x,sizeof(D6RowV1),sizeof(D6BatchV1),api.source_revision);
    CHECK(dlclose(handle)==0);
    return 0;
}
