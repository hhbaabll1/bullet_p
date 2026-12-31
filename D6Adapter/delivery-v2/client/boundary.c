/* Reuse the V2 boundary tests for the shipped batch library and both host precisions. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <d6x/library.h>
#ifndef HOST_GUARD
#include <d6x/original.h>
#endif
#include <sys/wait.h>
#include <errno.h>
#ifdef HOST_GUARD
int host_cases(const D6XApiV2*, D6XHandle,D6XHandle,unsigned);
#endif
#include <dlfcn.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(e) do { if (!(e)) { \
    fprintf(stderr,"%s:%d %s\n",__func__,__LINE__,#e); return 1; } } while (0)
#define EXPECT(e,want) do { D6Status observed=(e); if (observed!=(want)) { \
    fprintf(stderr,"%s:%d %s returned %d, expected %d\n", \
        __func__,__LINE__,#e,(int)observed,(int)(want));return 1; } } while (0)
#define LENGTH(p) ((uint32_t)strlen(p))
#define GUARD(x) unsigned char backup_##x[sizeof(x)]; \
    memset(&(x),0x59,sizeof(x)); memcpy(backup_##x,&(x),sizeof(x))
#define INTACT(x) CHECK(!memcmp(backup_##x,&(x),sizeof(x)))
_Static_assert(sizeof(D6XHandle)==8 && sizeof(float)==4,"incompatible scalar layout");

static int mapped(const char* path) {
    void* h=dlopen(path,RTLD_NOW|RTLD_NOLOAD);
    if (!h) return 0;
    return dlclose(h)==0 ? 1 : -1;
}

static int precision(const D6XApiV2* a) {
    const double invalid[]={DBL_MAX,-DBL_MAX,DBL_MIN,-DBL_MIN,INFINITY,-INFINITY,NAN};
    const double valid[]={1.0/3.0, -3.5, 0, FLT_MAX, FLT_MIN, FLT_TRUE_MIN};
    float out[6];
    GUARD(out);
    EXPECT(a->convert(valid,6,out,5),D6_CAPACITY);
    INTACT(out);
    for (size_t i=0;i<sizeof invalid/sizeof *invalid;++i) {
        /* The invalid last element must never leave a partially written prefix. */
        double src[]={1,2,3,4,5,invalid[i]};
        EXPECT(a->convert(src,6,out,6),D6X_RANGE);
        INTACT(out);
    }
    EXPECT(a->convert(valid,6,out,6),D6_OK);
    for (size_t i=0;i<6;++i) CHECK(out[i]==(float)valid[i]);
    return 0;
}

static int prepare(const D6XApiV2* a,D6XHandle s) {
    D6InputV1 x;
    struct Guarded { uint64_t before; D6BatchV1 batch; uint64_t after; } dst;
    GUARD(x);
    GUARD(dst);
    EXPECT(a->defaults(s,&x,sizeof x-1),D6_BUFFER_SIZE);
    INTACT(x);
    EXPECT(a->defaults(s,&x,sizeof x),D6_OK);
    CHECK(x.version==D6PREP_ABI_V1 && x.size==sizeof x);
    EXPECT(a->prepare(s,&x,sizeof x-1,&dst.batch,sizeof dst.batch,0),D6_BUFFER_SIZE);
    EXPECT(a->prepare(s,&x,sizeof x,&dst.batch,sizeof dst.batch-1,0),D6_BUFFER_SIZE);
    INTACT(dst);
#define PREPARE(cap) a->prepare(s,&x,sizeof x,&dst.batch,sizeof dst.batch,(cap))
    x.version=D6X_ABI_V2;
    EXPECT(PREPARE(0),D6_ABI_MISMATCH);
    x.version=D6PREP_ABI_V1;
    --x.size;
    EXPECT(PREPARE(0),D6_BUFFER_SIZE);
    ++x.size;
    EXPECT(PREPARE(D6PREP_MAX_ROWS+1),D6_CAPACITY);
    INTACT(dst);
    EXPECT(PREPARE(0),D6_OK);
    CHECK(dst.batch.count==0 && dst.batch.version==D6PREP_ABI_V1);
    memcpy(&dst,backup_dst,sizeof dst);
    x.desc.axis[0].drive=(D6Drive){0,128,8,0,1};
    x.desc.axis[0].target_velocity=8;
    EXPECT(PREPARE(0),D6_CAPACITY);
    INTACT(dst);
    x.desc.axis[0].drive.acceleration=2;
    EXPECT(PREPARE(1),D6_INVALID);
    INTACT(dst);
    x.desc.axis[0].drive.acceleration=0;
    EXPECT(PREPARE(1),D6_OK);
    CHECK(dst.before==UINT64_C(0x5959595959595959) && dst.after==dst.before);
    CHECK(dst.batch.count==1 && dst.batch.rows[0].kind==D6_ROW_DRIVE &&
          dst.batch.rows[0].axis==0 && (dst.batch.rows[0].flags&D6_DRIVE_LIMIT));
#undef PREPARE
    return 0;
}

#ifndef HOST_GUARD
static int capabilities(const D6XApiV2* a,D6XHandle s,int advanced) {
    D6XCapabilitiesV2 caps;
    D6XPolicyV2 policy;
    GUARD(caps);
    GUARD(policy);
    D6XRequestV2 req={D6X_ABI_V2,sizeof req,D6X_ROUTE_RAW,0,D6X_RAW,{0,0}};
    EXPECT(a->capabilities(s,&req,sizeof req-1,&caps,sizeof caps),D6_BUFFER_SIZE);
    EXPECT(a->capabilities(s,&req,sizeof req,&caps,sizeof caps-1),D6_BUFFER_SIZE);
#define CAPS() a->capabilities(s,&req,sizeof req,&caps,sizeof caps)
    req.version=D6PREP_ABI_V1;
    EXPECT(CAPS(),D6_ABI_MISMATCH);
    req.version=D6X_ABI_V2;
    req.reserved[0]=1;
    EXPECT(CAPS(),D6_INVALID);
    req.reserved[0]=0;
    req.required=UINT64_C(1)<<63;
    EXPECT(CAPS(),D6_INVALID);
    req.required=D6X_TGS_WARM;
    EXPECT(CAPS(),D6_UNSUPPORTED);
    req.required=D6X_RAW;
    req.route=UINT32_MAX;
    EXPECT(CAPS(),D6_INVALID);
    for (req.route=D6X_ROUTE_1;req.route<D6X_ROUTE_ORIGINAL;++req.route)
        EXPECT(CAPS(),D6_UNSUPPORTED);
    req.route=D6X_ROUTE_RAW;
    req.host_scalar_bytes=8;
    EXPECT(CAPS(),D6_ABI_MISMATCH);
    req.host_scalar_bytes=0;
    INTACT(caps);
    if (advanced) req.required|=D6X_POLICY|D6X_PREDICT;
    EXPECT(CAPS(),D6_OK);
    CHECK(caps.version==D6X_ABI_V2 && caps.size==sizeof caps &&
          caps.source_scalar_bytes==4 && caps.host_scalar_bytes==0 &&
          caps.max_rows==D6PREP_MAX_ROWS && caps.route==D6X_ROUTE_RAW);
    CHECK((caps.available&req.required)==req.required && caps.advanced==(uint32_t)advanced);
    CHECK(!(caps.available & ~(uint64_t)(D6X_RAW|D6X_REPEATABLE|D6X_POLICY|D6X_PREDICT)));
    CHECK(!memcmp(caps.revision,D6X_REVISION,sizeof caps.revision));
    for (uint32_t ext=D6X_EXT_HOST;ext<=D6X_EXT_TRANSACTION;++ext)
        if(ext!=D6X_EXT_ORIGINAL) EXPECT(a->extension(s,ext,D6X_ABI_V2,sizeof policy,&policy),D6_UNSUPPORTED);
    INTACT(policy);
    if (advanced) {
        EXPECT(a->extension(s,D6X_EXT_POLICY,D6PREP_ABI_V1,sizeof policy,&policy),D6_ABI_MISMATCH);
        EXPECT(a->extension(s,D6X_EXT_POLICY,D6X_ABI_V2,sizeof policy-1,&policy),D6_BUFFER_SIZE);
        INTACT(policy);
        EXPECT(a->extension(s,D6X_EXT_POLICY,D6X_ABI_V2,sizeof policy,&policy),D6_OK);
        CHECK(policy.version==D6X_ABI_V2 && policy.size==sizeof policy && policy.predict && policy.capture);
    } else {
        CHECK(!(caps.available&(D6X_POLICY|D6X_PREDICT)));
        EXPECT(a->extension(s,D6X_EXT_POLICY,D6X_ABI_V2,sizeof policy,&policy),D6_UNSUPPORTED);
        INTACT(policy);
    }
#undef CAPS
    return 0;
}

static int world_test(const D6XApiV2* a,D6XHandle m,D6XHandle s,D6XHandle* prior,void* library) {
    D6XRequestV2 req={D6X_ABI_V2,sizeof req,D6X_ROUTE_ORIGINAL,0,D6X_TGS_WARM,{0,0}};
    D6XCapabilitiesV2 caps;
    GUARD(caps);
    EXPECT(a->capabilities(s,&req,sizeof req,&caps,sizeof caps),D6_UNSUPPORTED);
    INTACT(caps);
    req.required=D6X_ORIGINAL_SOLVE|D6X_TWO_PHASE|D6X_RESTART|D6X_STORED_DELTA;
    EXPECT(a->capabilities(s,&req,sizeof req,&caps,sizeof caps),D6_OK);
    CHECK(caps.backend==D6X_PGS && caps.route==D6X_ROUTE_ORIGINAL && (caps.available&req.required)==req.required);
    D6XOriginalV2 o;
    GUARD(o);
    EXPECT(a->extension(s,D6X_EXT_ORIGINAL,D6PREP_ABI_V1,sizeof o,&o),D6_ABI_MISMATCH);
    EXPECT(a->extension(s,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o-1,&o),D6_BUFFER_SIZE);
    INTACT(o);
    EXPECT(a->extension(s,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o),D6_OK);
    D6OWorld w;
    D6OBody b;
    D6OJoint j;
    D6XHandle h=0;
    EXPECT(o.defaults(&w,sizeof w,&b,sizeof b,&j,sizeof j),D6_OK);
    EXPECT(o.create(s,&w,sizeof w,&h),D6_OK);
    CHECK(h && h!=*prior && waitpid(-1,NULL,WNOHANG)==0);
    if(*prior) EXPECT(o.destroy(*prior),D6X_STALE);
    EXPECT(a->release(s),D6_BUSY);
    EXPECT(a->close(m),D6_BUSY);
    D6XLibrary lib={library,*a};
    EXPECT(d6x_library_close(&lib),D6_BUSY);
    CHECK(lib.mapping==library);
    EXPECT(o.destroy(h),D6_OK);
    EXPECT(o.destroy(h),D6X_STALE);
    CHECK(waitpid(-1,NULL,WNOHANG)==-1 && errno==ECHILD);
    *prior=h;
    return 0;
}
#endif
static int too_many(const D6XApiV2* a,const char* path) {
    D6XHandle m=0,s=0;
    D6InputV1 input={0};
    D6BatchV1 rows;
    GUARD(rows);
    input.version=D6PREP_ABI_V1;
    input.size=sizeof input;
    EXPECT(a->open(path,LENGTH(path),&m),D6_OK);
    EXPECT(a->acquire(m,0,&s),D6_OK);
    EXPECT(a->prepare(s,&input,sizeof input,&rows,sizeof rows,1),D6_CAPACITY);
    INTACT(rows);
    EXPECT(a->release(s),D6_OK);
    EXPECT(a->close(m),D6_OK);
    return 0;
}

int main(int argc,char** argv) {
    CHECK(argc==7);
    const char *runtime=argv[1],*provider=argv[2],*legacy=argv[3],*missing_entry=argv[4];
    CHECK(setenv("D6X_LEGACY_REAL",provider,1)==0);
    D6XHandle old_module=0,old_session=0;
#ifndef HOST_GUARD
    D6XHandle old_world=0;
#endif
    for (int round=0;round<2;++round) {
#ifdef HOST_GUARD
        CHECK(!mapped(provider) && !mapped(legacy));
        D6XQueryFn q=d6x_host_query;
#else
        CHECK(!mapped(runtime) && !mapped(provider) && !mapped(legacy));
        void* h=dlopen(runtime,RTLD_NOW|RTLD_LOCAL);
        if (!h) {fprintf(stderr,"dlopen: %s\n",dlerror());return 1;}
        D6XQueryFn q=(D6XQueryFn)dlsym(h,D6X_ENTRY);
        CHECK(q && q==(D6XQueryFn)dlvsym(h,D6X_ENTRY,"D6X_2.0"));
        CHECK(!dlvsym(h,D6X_ENTRY,"D6X_1.0"));
#endif
        D6XApiV2 a;
        GUARD(a);
        EXPECT(q(D6PREP_ABI_V1,sizeof a,&a),D6_ABI_MISMATCH);
        EXPECT(q(D6X_ABI_V2,sizeof a-1,&a),D6_BUFFER_SIZE);
        EXPECT(q(D6X_ABI_V2,sizeof a,NULL),D6_INVALID);
        INTACT(a);
        EXPECT(q(D6X_ABI_V2,sizeof a,&a),D6_OK);
        CHECK(a.version==D6X_ABI_V2 && a.size==sizeof a && a.provider_abi==D6PREP_ABI_V1);
        CHECK(a.row_bytes==sizeof(D6RowV1) && a.input_bytes==sizeof(D6InputV1) &&
              a.batch_bytes==sizeof(D6BatchV1) && a.handle_bytes==sizeof(D6XHandle));
        CHECK(a.open && a.close && a.acquire && a.release && a.capabilities && a.extension &&
              a.defaults && a.prepare && a.convert && a.message && a.can_unload);
        char message[256];
        GUARD(message);
        D6Status short_msg=a.message(D6X_STALE,message,1);
        CHECK(short_msg==D6_BUFFER_SIZE || short_msg==D6_CAPACITY);
        INTACT(message);
        EXPECT(a.message(D6X_STALE,message,sizeof message),D6_OK);
        CHECK(message[0] && memchr(message,'\0',sizeof message));
        EXPECT(a.can_unload(),D6_OK);
        CHECK(precision(&a)==0);
        const char* missing="/dev/null/not-a-library.so";
        D6XHandle m=0,s=0,base=0;
        EXPECT(a.open(missing,LENGTH(missing),&m),D6_OPEN_FAILED);
        EXPECT(a.open(missing_entry,LENGTH(missing_entry),&m),D6_ENTRY_MISSING);
        CHECK(!m && !mapped(missing_entry));
        EXPECT(a.open(argv[5],LENGTH(argv[5]),&m),D6_ABI_MISMATCH);
        CHECK(!m && !mapped(argv[5]));
        EXPECT(a.open(provider,LENGTH(provider),&m),D6_OK);
        CHECK(m && mapped(provider)==1);
        EXPECT(a.can_unload(),D6_BUSY);
        EXPECT(a.acquire(m,UINT32_C(1)<<31,&s),D6_INVALID);
        CHECK(!s);
        EXPECT(a.acquire(m,D6X_ADVANCED,&s),D6_OK);
        EXPECT(a.acquire(m,0,&base),D6_OK);
        CHECK(s && base && m!=s && s!=base && m!=base);
        EXPECT(a.close(m),D6_BUSY);
        EXPECT(a.can_unload(),D6_BUSY);
        EXPECT(a.close(s),D6X_STALE);
        EXPECT(a.release(m),D6X_STALE);
        D6InputV1 scratch;
        GUARD(scratch);
        EXPECT(a.defaults(m,&scratch,sizeof scratch),D6X_STALE);
        if (round) {
            /* Calls only through the newly obtained table, never a stale pointer. */
            EXPECT(a.defaults(old_session,&scratch,sizeof scratch),D6X_STALE);
            EXPECT(a.close(old_module),D6X_STALE);
            EXPECT(a.release(old_session),D6X_STALE);
        }
        INTACT(scratch);
#ifdef HOST_GUARD
        CHECK(host_cases(&a,m,s,(unsigned)atoi(argv[1]))==0);
#else
        CHECK(capabilities(&a,s,1)==0 && capabilities(&a,base,0)==0);
        CHECK(world_test(&a,m,s,&old_world,h)==0);
#endif
        CHECK(prepare(&a,s)==0 && prepare(&a,base)==0);
        EXPECT(a.release(s),D6_OK);
        EXPECT(a.release(s),D6X_STALE);
        EXPECT(a.defaults(s,&scratch,sizeof scratch),D6X_STALE);
        INTACT(scratch);
        EXPECT(a.close(m),D6_BUSY);
        EXPECT(a.release(base),D6_OK);
        EXPECT(a.close(m),D6_OK);
        CHECK(!mapped(provider));
        EXPECT(a.close(m),D6X_STALE);
        old_session=s;old_module=m;

        m=0;s=0;
        EXPECT(a.open(legacy,LENGTH(legacy),&m),D6_OK);
        CHECK(mapped(legacy)==1 && mapped(provider)==1);
        EXPECT(a.acquire(m,D6X_ADVANCED,&s),D6_UNSUPPORTED);
        CHECK(!s);
        EXPECT(a.acquire(m,0,&s),D6_OK);
#ifndef HOST_GUARD
        CHECK(capabilities(&a,s,0)==0);
#endif
        CHECK(prepare(&a,s)==0);
        EXPECT(a.release(s),D6_OK);
        EXPECT(a.close(m),D6_OK);
        CHECK(!mapped(legacy) && !mapped(provider));
        CHECK(too_many(&a,argv[6])==0 && !mapped(argv[6]));
        EXPECT(a.can_unload(),D6_OK);
#ifndef HOST_GUARD
        CHECK(dlclose(h)==0 && !mapped(runtime));
#endif
        printf("PASS boundary round=%d route_or_library=%s scalar_bytes=%u real_provider_unloaded=1\n",
               round+1,argv[1],a.host_scalar_bytes);
    }
    puts("PASS C11 ABI version, layouts, precision, capacity, capability gates, legacy V1, busy/stale and two real load/unload cycles");
    return 0;
}
