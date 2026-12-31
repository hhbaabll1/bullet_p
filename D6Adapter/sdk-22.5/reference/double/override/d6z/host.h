#ifndef D6Z_HOST_H
#define D6Z_HOST_H
#include <d6v/host.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6Z_EXT_HOST UINT32_C(0x44365A0A)
#define D6Z_ABI_V2 D6X_ABI_V2
/* Explicit per-step coordinate policy on a double host. Never a world default.
   RELATIVE64 computes physical pair separation before the source row ABI.
   GRID32 rounds only the translation predictor on D6-only dynamic endpoints. */
enum { D6Z_RELATIVE64=1, D6Z_GRID32=2, D6Z_RHS32=3, D6Z_ISLAND32=4 };
/* D6-only two-phase island on a double host. Explicit D6J_SOURCE32 only.
   Reproduce the source inertia, response and full COM integration on active
   D6 endpoints. Unrelated bodies stay at host width. No native constraints,
   interleaving, contacts or CCD. Absolute positions use the source grid. */
/* RHS32 is an explicit double-host step for D6J_SOURCE32 PGS rows.
   Free motion retains host width. Round constrained axial spin and translation
   components of axis-aligned prepared linear rows on D6-exclusive bodies.
   Native SI neighbours keep host integration. No contacts or interleaving.
   In this mode position_bytes is 8. The low 3 bits in reserved are the
   applied XYZ prediction mask on A, bits 3..5 on B. Bits 6 and 7
   denote axial constraint rotation prediction on A and B respectively. */
typedef struct {
    uint32_t version,size,mode,order;
    uint32_t source_count,active_count,position_bytes,reserved;
    uint64_t completed;
    /* Unprojected B-A at preparation, COM to B arms, all in world axes.
       order is the first SI row preparation ordinal, UINT32_MAX if absent. */
    double gap[3],arm[2][3],error[D6PREP_MAX_ROWS];
} D6ZInfoV2;
typedef struct {
    uint32_t version,size,scalar_bytes,info_bytes;
    D6Status (*step)(D6XHandle,const D6TOptionsV2*,uint32_t,const D6XStepV2*,uint32_t,uint32_t);
    D6Status (*read)(D6XHandle,D6XHandle,D6ZInfoV2*,uint32_t);
} D6ZHostV2;
#ifdef __cplusplus
}
#endif
#endif
