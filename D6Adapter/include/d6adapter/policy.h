#ifndef D6ADAPTER_POLICY_H
#define D6ADAPTER_POLICY_H
#include "prep.h"

typedef struct {
    float inverse_mass[2];
    D6Vec3 local[2],inertia[2][3],root[2][3]; /* inverse inertia and its square root, columns */
} D6MetricV1;

enum {
    D6_RESPONSE_REGULAR, D6_RESPONSE_INVALID, D6_RESPONSE_TINY, D6_RESPONSE_ZERO_MASS,
    D6_RESPONSE_EXACT_ZERO, D6_RESPONSE_INCONSISTENT, D6_RESPONSE_UNSUPPORTED
};
typedef struct {
    uint32_t version,size,mode,limits_are_forces,omitted;
    D6BatchV1 source,active;
    D6MetricV1 metric;
    int32_t origin[D6PREP_MAX_ROWS]; /* source identity, not a substitute for T */
    uint32_t index[D6PREP_MAX_ROWS]; /* index before exact compaction */
    float weights[D6PREP_MAX_ROWS][D6PREP_MAX_ROWS];
    float response[D6PREP_MAX_ROWS],unscaled[D6PREP_MAX_ROWS];
    uint32_t classification[D6PREP_MAX_ROWS];
} D6PolicyPlanV1;

typedef struct {
    float constant,unbiased,inverse_diagonal,cfm;
    uint32_t small;
} D6CoefficientsV1;
#endif
