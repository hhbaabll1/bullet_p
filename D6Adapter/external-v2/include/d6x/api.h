#ifndef D6X_EXTERNAL_API_H
#define D6X_EXTERNAL_API_H
#include <d6adapter/advanced.h>
#ifdef __cplusplus
extern "C" {
#endif

#define D6X_ABI_V2 UINT32_C(0x00020000)
#define D6X_ENTRY "d6x_query"
#define D6X_REVISION "c5565bdba89be4ca04ba24e51b066f710b6dd704"
typedef uint64_t D6XHandle;
enum { D6X_NO_JOINT=13, D6X_DUPLICATE_ID=14, D6X_HOST_REJECTED=15,
       D6X_NO_SAMPLE=16, D6X_STALE=17, D6X_RANGE=18 };
enum { D6X_ADVANCED=1u };
enum { D6X_PGS=1, D6X_TGS=2 };
enum { D6X_EXT_POLICY=1, D6X_EXT_HOST=2, D6X_EXT_ORIGINAL=3,
       D6X_EXT_PHASES=4, D6X_EXT_TRANSACTION=5 };
enum { D6X_ROUTE_RAW=0, D6X_ROUTE_1=1, D6X_ROUTE_2=2, D6X_ROUTE_3A=3,
       D6X_ROUTE_3B=4, D6X_ROUTE_ORIGINAL=5 };
/* Features are scoped to one session and one route, never a global fallback. */
enum {
    D6X_RAW=1u<<0, D6X_REPEATABLE=1u<<1, D6X_POLICY=1u<<2, D6X_PREDICT=1u<<3,
    D6X_HOST=1u<<4, D6X_FEEDBACK=1u<<5, D6X_SNAPSHOT=1u<<6,
    D6X_SI_WARM=1u<<7, D6X_TGS_WARM=1u<<8, D6X_PHASE_CONTROL=1u<<9,
    D6X_STORED_DELTA=1u<<10, D6X_RESTART=1u<<11, D6X_ORIGINAL_SOLVE=1u<<12,
    D6X_STEP_ROLLBACK=1u<<13, D6X_PREPARED_ROWS=1u<<14, D6X_TWO_PHASE=1u<<15
};
typedef struct {
    uint32_t version,size,route,host_scalar_bytes;
    uint64_t required;
    uint32_t reserved[2];
} D6XRequestV2;
typedef struct {
    uint32_t version,size,route,host_scalar_bytes;
    uint64_t available;
    uint32_t backend,source_scalar_bytes,max_rows,advanced;
    char revision[41];
    uint8_t reserved[7];
} D6XCapabilitiesV2;

/* No borrowed function pointer into a provider escapes the session. For
   capture/predict only, a nonnegative reuse reason is returned via reason
   on a completed policy check. Failed admission never changes the result. */
typedef struct {
    uint32_t version,size,metric_bytes,plan_bytes,coefficient_bytes,context_bytes,cache_bytes,candidate_bytes;
    D6Status (*transform)(D6XHandle,const D6BatchV1*,uint32_t,const D6MetricV1*,uint32_t,
                          uint32_t mode,uint32_t omit,uint32_t forces,D6PolicyPlanV1*,uint32_t);
    D6Status (*coefficients)(D6XHandle,const D6RowV1*,uint32_t,float dt,float response,float speed,
                             uint32_t allow_small,D6CoefficientsV1*,uint32_t);
    D6Status (*capture)(D6XHandle,const D6PolicyPlanV1*,uint32_t,const D6ReuseContextV1*,uint32_t,
                        const float* position,const float* velocity,uint32_t count,D6CacheV1*,uint32_t,D6ReuseResult*);
    D6Status (*predict)(D6XHandle,const D6CacheV1*,uint32_t,const D6PolicyPlanV1*,uint32_t,
                        const D6ReuseContextV1*,uint32_t,D6CandidateV1*,uint32_t,D6ReuseResult*);
} D6XPolicyV2;
typedef struct {
    uint32_t version,size,provider_abi,handle_bytes,input_bytes,batch_bytes,row_bytes,request_bytes;
    uint32_t capability_bytes,host_scalar_bytes,source_scalar_bytes,max_rows;
    D6Status (*open)(const char* absolute_path,uint32_t path_bytes,D6XHandle* module);
    D6Status (*close)(D6XHandle module);
    D6Status (*acquire)(D6XHandle module,uint32_t flags,D6XHandle* session);
    D6Status (*release)(D6XHandle session);
    D6Status (*capabilities)(D6XHandle,const D6XRequestV2*,uint32_t,D6XCapabilitiesV2*,uint32_t);
    D6Status (*extension)(D6XHandle,uint32_t id,uint32_t version,uint32_t bytes,void* out);
    D6Status (*defaults)(D6XHandle,D6InputV1*,uint32_t);
    D6Status (*prepare)(D6XHandle,const D6InputV1*,uint32_t,D6BatchV1*,uint32_t,uint32_t row_capacity);
    /* Accept exact FP32 inputs or finite representable nearest rounding. Reject
       overflow and nonzero inputs that would round to zero. */
    D6Status (*convert)(const double* src,uint32_t count,float* dst,uint32_t capacity);
    D6Status (*message)(D6Status,char* out,uint32_t bytes);
    D6Status (*can_unload)(void);
} D6XApiV2;
typedef D6Status (*D6XQueryFn)(uint32_t,uint32_t,D6XApiV2*);
/* This entry is supplied by libD6External.so.2, without a host solver. */
D6Status d6x_query(uint32_t version,uint32_t bytes,D6XApiV2* out);
/* Only the corresponding static host archive supplies this entry. */
#if defined(D6_HOST_BYTES) && D6_HOST_BYTES==4
#define d6x_host_query d6x_host_query_f32
#elif defined(D6_HOST_BYTES) && D6_HOST_BYTES==8
#define d6x_host_query d6x_host_query_f64
#endif
#ifdef d6x_host_query
D6Status d6x_host_query(uint32_t version,uint32_t bytes,D6XApiV2* out);
#endif
#ifdef __cplusplus
}
#endif
#endif
