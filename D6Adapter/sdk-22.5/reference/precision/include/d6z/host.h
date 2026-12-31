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
enum { D6Z_RELATIVE64=1, D6Z_GRID32=2 };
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
