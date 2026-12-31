#ifndef D6H_HOST_H
#define D6H_HOST_H
#include <d6w/host.h>
#include <d6t/host.h>
#include <d6i/host.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6H_EXT_HOST UINT32_C(0x44364808)
#define D6H_ABI_V2 D6X_ABI_V2
enum { D6H_BASE, D6H_LOAD, D6H_P_BEGIN, D6H_P_END, D6H_V_RESET, D6H_V_BEGIN, D6H_V_END };
typedef struct {
    /* Effective motion width, valid bits, then xyz linear and xyz angular.
       All samples after LOAD are deltas, not absolute velocities. */
    uint32_t bytes,mask;
    double sample[7][6];
} D6HBodyV2;
typedef struct {
    uint32_t version,size,policy,feedback_bytes;
    D6TTraceV2 phase;
    D6HBodyV2 body[2];
} D6HTraceV2;
typedef struct {
    uint32_t version,size,scalar_bytes,trace_bytes;
    D6Status (*step)(D6XHandle,const D6TOptionsV2*,uint32_t,const D6XStepV2*,uint32_t);
    D6Status (*read)(D6XHandle,D6XHandle,D6HTraceV2*,uint32_t);
} D6HHostV2;
#ifdef __cplusplus
}
#endif
#endif
