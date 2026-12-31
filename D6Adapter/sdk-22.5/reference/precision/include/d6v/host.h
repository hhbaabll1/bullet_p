#ifndef D6V_HOST_H
#define D6V_HOST_H
#include <d6h/host.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6V_EXT_HOST UINT32_C(0x44365609)
#define D6V_ABI_V2 D6X_ABI_V2
typedef struct {
    /* valid marks an integrated dynamic endpoint. bytes is its motion width.
       Pose layout is COM xyz followed by a row-major basis. inverse records
       the actual host world inverse inertia tensor after the substep. */
    uint32_t bytes,valid;
    double before[12],after[12],inverse[9];
} D6VBodyV2;
typedef struct {
    uint32_t version,size;
    D6HTraceV2 paired;
    D6VBodyV2 body[2];
} D6VTraceV2;
typedef struct {
    uint32_t version,size,scalar_bytes,trace_bytes;
    D6Status (*step)(D6XHandle,const D6TOptionsV2*,uint32_t,const D6XStepV2*,uint32_t);
    D6Status (*read)(D6XHandle,D6XHandle,D6VTraceV2*,uint32_t);
} D6VHostV2;
#ifdef __cplusplus
}
#endif
#endif
