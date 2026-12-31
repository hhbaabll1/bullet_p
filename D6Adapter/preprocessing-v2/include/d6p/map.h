#ifndef D6P_MAP_H
#define D6P_MAP_H
#include <d6adapter/policy.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6P_ABI_V2 UINT32_C(0x00020000)
#define D6P_ENTRY "d6p_query"
enum { D6P_SINGLE=1, D6P_POSITION=2, D6P_VELOCITY=4 };
/* The first dimension is 0=single, 1=position, 2=velocity. These are
   independent cumulative samples. Never add phase totals together. */
typedef struct {
    uint32_t version,size,count,phases;
    uint32_t backend_to_active[D6PREP_MAX_ROWS];
    double total[3][D6PREP_MAX_ROWS];
} D6PInputV2;
typedef struct {
    uint32_t version,size,source_count,active_count,phases;
    uint32_t omitted_source_mask,mixed_mask,cross_kind_mask;
    /* Original inspectD6ImpulseTransform status. Zero is necessary but
       not sufficient for inverse/reuse. Forward projection never inverts T. */
    uint32_t transform_status;
    double forward_residual;
    int32_t sorted_to_source[D6PREP_MAX_ROWS],sorted_to_active[D6PREP_MAX_ROWS];
    int32_t active_to_backend[D6PREP_MAX_ROWS],backend_to_active[D6PREP_MAX_ROWS];
    /* Only filtered applies eOUTPUT_FORCE in active coordinates before T^t. */
    float active[3][D6PREP_MAX_ROWS],source[3][D6PREP_MAX_ROWS],filtered[3][D6PREP_MAX_ROWS];
} D6PResultV2;
typedef struct {
    uint32_t version,size,plan_bytes,input_bytes,result_bytes;
    D6Status (*project)(const D6PolicyPlanV1*,uint32_t,const D6PInputV2*,uint32_t,D6PResultV2*,uint32_t);
} D6PApiV2;
typedef D6Status (*D6PQueryFn)(uint32_t,uint32_t,D6PApiV2*);
#if defined(__GNUC__) || defined(__clang__)
__attribute__((visibility("default")))
#endif
D6Status d6p_query(uint32_t version,uint32_t bytes,D6PApiV2* out);
#ifdef __cplusplus
}
#endif
#endif
