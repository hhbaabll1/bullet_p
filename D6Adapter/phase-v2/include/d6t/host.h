#ifndef D6T_HOST_H
#define D6T_HOST_H
#include <d6c/host.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6T_EXT_HOST UINT32_C(0x4436540B)
#define D6T_ABI_V2 UINT32_C(0x00020000)
enum {D6T_RESTART=1,D6T_WARM=2,D6T_ALLOW_SCALED=4,D6T_KINEMATIC=8};
typedef struct {
    uint32_t version,size,position_iterations,velocity_iterations,flags,reserved;
} D6TOptionsV2;
typedef struct {
    double position_initial,position_total,velocity_initial,velocity_total;
    double position_rhs,velocity_rhs,lower,upper;
} D6TRowV2;
typedef struct {
    uint32_t version,size,count,position_iterations,velocity_iterations,flags,stored;
    uint32_t position_seed_rows,velocity_seed_rows,integrated,broken,reserved;
    uint64_t completed;
    double dt;
    double position_linear[2][3],position_angular[2][3],final_linear[2][3],final_angular[2][3];
    double linear_impulse[3],angular_impulse[3];
    D6TRowV2 rows[D6PREP_MAX_ROWS];
} D6TTraceV2;
typedef struct {
    uint32_t version,size,options_bytes,trace_bytes,scalar_bytes,reserved;
    /* Explicit finite-budget SI driver. Does not change normal step dispatch. */
    D6Status (*step)(D6XHandle,const D6TOptionsV2*,uint32_t,const D6XStepV2*,uint32_t);
    D6Status (*read)(D6XHandle,D6XHandle,D6TTraceV2*,uint32_t);
} D6THostV2;
#ifdef __cplusplus
}
#endif
#endif
