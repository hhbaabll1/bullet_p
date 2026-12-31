#ifndef D6P_HOST_H
#define D6P_HOST_H
#include <d6b/host.h>
#include <d6p/map.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6P_EXT_HOST UINT32_C(0x44365007)
/* Served by the existing V2 host query. Host velocities remain untouched.
   A frame is valid only for its owner, revision and completed physical step. */
typedef struct {
    uint32_t version,size,backend,interleaved,substep,group,native_float,iterations;
    uint64_t id,revision,completed;
    D6PolicyPlanV1 plan;
    D6PInputV2 input;
    D6PResultV2 result;
    /* Slot order within this joint's prepared batch, using the host sign on B.
       Preserve measured geometry for diagnosis of projected arms. */
    double prepared[D6PREP_MAX_ROWS][12];
    double final_total[D6PREP_MAX_ROWS];
    uint32_t sampled,disabled_host_preprocessing;
} D6PTraceV2;
typedef struct {
    uint32_t version,size,trace_bytes,scalar_bytes;
    /* Output [substep][requested joint], capacity measured in records.
       Step exactly once. Caller retains the array. No output is published
       on error. A subsequent failure cannot rewind a completed substep. */
    D6Status (*step)(D6XHandle,const D6XStepV2*,uint32_t,const D6XHandle*,uint32_t,
                     D6PTraceV2*,uint32_t,uint32_t);
} D6PHostV2;
#ifdef __cplusplus
}
#endif
#endif
