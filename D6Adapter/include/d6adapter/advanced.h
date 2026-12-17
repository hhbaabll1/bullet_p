#ifndef D6ADAPTER_ADVANCED_H
#define D6ADAPTER_ADVANCED_H
#include "reuse.h"
#ifdef __cplusplus
extern "C" {
#endif
#define D6_POLICY_ENTRY "d6policy_query"
/* Trusted source rows from the same provider. No second call to the shader.
   The classifier reports tiny/zero responses even if a backend cannot solve them. */
typedef D6Status (*D6TransformFn)(const D6BatchV1*,const D6MetricV1*,uint32_t mode,
                                uint32_t omit,uint32_t forceLimits,D6PolicyPlanV1*);
typedef D6Status (*D6CoefficientsFn)(const D6RowV1*,float dt,float response,float speed,
                                   uint32_t allowSmall,D6CoefficientsV1*);
typedef struct {
    uint32_t version,size,metric_bytes,plan_bytes,coefficient_bytes;
    D6TransformFn transform;
    D6CoefficientsFn coefficients;
    D6ReuseApiV1 reuse;
} D6PolicyApiV1;
typedef D6Status (*D6PolicyQueryFn)(uint32_t,uint32_t,D6PolicyApiV1*);
#if defined(D6PREP_EXPORTS)
__attribute__((visibility("default")))
#endif
D6Status d6policy_query(uint32_t version,uint32_t bytes,D6PolicyApiV1* out);
#ifdef __cplusplus
}
#endif
#endif
