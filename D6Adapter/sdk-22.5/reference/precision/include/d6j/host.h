#ifndef D6J_HOST_H
#define D6J_HOST_H
#include <d6r/host.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6J_EXT_HOST UINT32_C(0x44364a06)
#define D6J_ABI_V2 D6X_ABI_V2
#define D6J_MAX_TRACE UINT32_C(4096)
/* Scalar arithmetic chosen once at joint creation. Existing D6K and D6E
   entries keep the dispatch of the linked solver, including SIMD. */
enum {
    D6J_SOURCE32=1, /* source-compatible coefficients, binary32 scalar row */
    D6J_MIXED64=2,  /* source-compatible coefficients, binary64 scalar row */
    D6J_HOST64=3    /* native double preparation and binary64 scalar row */
};
/* Solver signs, after preparation. angular_component includes angular scale.
   inv_mass is the solver body's component-wise inverse mass. movable is a
   two-bit mask for A/B. scale is applied to linear response in SCALED only. */
typedef struct {
    uint32_t version,size,policy,mode,movable,reserved;
    double previous,rhs,cfm,inverse_diagonal,lower,upper,scale[2];
    double linear[2][3],angular[2][3],inv_mass[2][3],angular_component[2][3];
    double linear_factor[2][3],angular_factor[2][3],delta_linear[2][3],delta_angular[2][3];
} D6JInputV2;
typedef struct {
    uint32_t version,size,arithmetic_bytes,clamp; /* 0 in range, 1 lower, 2 upper */
    double begin,dot[2],mul[2],sub_a,raw,candidate,stored,applied,stored_delta,residual;
    double new_linear[2][3],new_angular[2][3];
    double cfm_term,products[2][2][3],xy[2][2],projection[2][2];
    double linear_add[2][3],angular_add[2][3];
} D6JResultV2;
typedef struct {
    uint32_t version,size,index,call,row,recorded,total,policy;
    D6JInputV2 input;
    D6JResultV2 result;
} D6JSampleV2;
typedef struct {
    uint32_t version,size,policy,backend,host_bytes,coefficient_bytes,row_bytes,capacity;
} D6JInfoV2;
typedef struct {
    uint32_t version,size,scalar_bytes,input_bytes,result_bytes,sample_bytes,info_bytes,max_trace;
    /* D6K sweep semantics. Only prepared external D6 PGS rows are affected.
       The setting is dormant while the joint is routed to TGS. */
    D6Status (*create)(D6XHandle,D6XHandle,const D6XJointV2*,uint32_t,uint32_t,uint32_t,D6XHandle*);
    D6Status (*info)(D6XHandle,D6XHandle,D6JInfoV2*,uint32_t);
    D6Status (*evaluate)(const D6JInputV2*,uint32_t,D6JResultV2*,uint32_t);
    /* Capture is off by default. Keep a bounded prefix of the most recent
       completed physical substep. Changing capacity clears the old sample. */
    D6Status (*capture)(D6XHandle,D6XHandle,uint32_t);
    D6Status (*read)(D6XHandle,D6XHandle,uint32_t,D6JSampleV2*,uint32_t);
} D6JHostV2;
#ifdef __cplusplus
}
#endif
#endif
