#ifndef D6E_HOST_H
#define D6E_HOST_H
#include <d6k/host.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6E_EXT_HOST UINT32_C(0x44364505)
#define D6E_ABI_V2 D6X_ABI_V2
/* Optional ordinary SI creation. Regular rows stay in the host. Only
   the adapter's tiny scaled response override uses its own coefficients. */
#define D6E_ORDINARY UINT32_MAX
enum { D6E_COMPAT=0, D6E_NATIVE=1 };
/* Input row is an active source row. Angular vectors already include their
   moment arms. Matrices are inverse inertia in world axes, row major. Supply
   zero mass response and zero inertia for static and kinematic endpoints.
   Speed is the projected initial velocity including scheduled loads once. */
typedef struct {
    uint32_t version,size,reserved,limits_are_forces,allow_small_spring,allow_small_scaled_response;
    D6RowV1 row;
    D6MassScale scale;
    double dt,speed,inverse_mass[2],inverse_inertia[2][3][3];
} D6EInputV2;
typedef struct {
    uint32_t version,size;
    double response,unscaled,inverse_diagonal,position_rhs,velocity_rhs,cfm,lower,upper;
} D6EResultV2;
typedef struct {
    uint32_t version,size,mode,backend,scalar_bytes,source_bytes;
    /* A TGS step obeys the existing host settings. Resolve its actual
       arithmetic using D6KTraceV2.map.native_float. */
    uint32_t pgs_coefficient_bytes,prepared;
} D6EInfoV2;
typedef struct {
    uint32_t version,size,scalar_bytes,input_bytes,result_bytes,info_bytes;
    /* Same lifetime and SI sweep semantics as D6KHostV2.create. Mode is
       immutable for the joint. Only a double host supports D6E_NATIVE. */
    D6Status (*create)(D6XHandle,D6XHandle,const D6XJointV2*,uint32_t,uint32_t sweeps,
                       uint32_t mode,D6XHandle*);
    D6Status (*info)(D6XHandle,D6XHandle,D6EInfoV2*,uint32_t);
    /* Pure double PGS calculation before break-force clipping. Does not
       transform J or invoke the solver. Errors leave output unchanged. */
    D6Status (*evaluate)(const D6EInputV2*,uint32_t,D6EResultV2*,uint32_t);
} D6EHostV2;
#ifdef __cplusplus
}
#endif
#endif
