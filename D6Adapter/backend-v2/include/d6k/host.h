#ifndef D6K_HOST_H
#define D6K_HOST_H
#include <d6p/host.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6K_ABI_V2 UINT32_C(0x00020000)
#define D6K_EXT_HOST UINT32_C(0x44364b08)
/* Indexed by active ordinal. Quantities depend on the chosen solver.
   PGS stores both folded RHS terms. TGS reports initial constants separately
   from the last actual iteration, including the active elapsed-time bias. */
typedef struct {
    uint32_t ready,position_count,velocity_count,slot;
    double dt,h,response,initial_speed,kinematic_speed,target_velocity;
    double initial_bias,bias_scale,max_bias,velocity_multiplier,lower,upper;
    double inverse_diagonal,cfm,position_rhs,velocity_rhs;
    double last_position_rhs,last_velocity_rhs,position_impulse,velocity_impulse;
    double arm[2][3],correction[2][3],locked[2][3],spin[2][3];
    /* Last BEFORE event per stage (SINGLE/POSITION/VELOCITY).
       Host order [linear A, angular A, linear B, angular B]. */
    double jacobian[3][12],rhs[3],diagonal[3],multiplier[3];
} D6KRowV2;
typedef struct {
    D6PTraceV2 map;
    D6KRowV2 rows[D6PREP_MAX_ROWS];
} D6KTraceV2;
typedef struct {
    uint32_t version,size,trace_bytes,scalar_bytes;
    /* Advanced source-mode rigid D6. SI position sweeps: 0 keeps SINGLE,
       n>0 switches this object's RHS after n ordinary SI iterations.
       Interleaved SI uses the actual world phase. */
    D6Status (*create)(D6XHandle session,D6XHandle world,const D6XJointV2*,uint32_t,
                       uint32_t positionSweeps,D6XHandle* joint);
    D6Status (*step)(D6XHandle,const D6XStepV2*,uint32_t,const D6XHandle*,uint32_t,
                     D6KTraceV2*,uint32_t,uint32_t);
} D6KHostV2;
#ifdef __cplusplus
}
#endif
#endif
