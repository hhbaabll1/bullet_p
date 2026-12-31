#ifndef D6R_HOST_H
#define D6R_HOST_H
#include <d6k/host.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6R_ABI_V2 UINT32_C(0x00020000)
#define D6R_EXT_HOST UINT32_C(0x44365209)
enum { D6R_NATIVE=1,D6R_STORED=2,D6R_SCALED=3 };
enum { D6R_CUSTOM=0,D6R_SCALAR=1,D6R_SSE2=2,D6R_FMA=3 };
/* Per active row of the last completed physical step, not backend slot.
   previous, total and residual describe the last invocation. stored_delta
   is not necessarily the applied delta for native unscaled updates. */
typedef struct {
    uint32_t kernel,calls,variant,position_calls,velocity_calls,reserved;
    double previous,total,stored_delta,residual,linear0,linear1;
} D6RRowV2;
typedef struct {
    uint32_t version,size,count,stored;
    D6RRowV2 rows[D6PREP_MAX_ROWS];
} D6RTraceV2;
typedef struct {
    uint32_t version,size,trace_bytes,scalar_bytes;
    D6Status (*set_stored)(D6XHandle world,uint32_t on);
    D6Status (*read)(D6XHandle world,D6XHandle joint,D6RTraceV2*,uint32_t bytes);
} D6RHostV2;
#ifdef __cplusplus
}
#endif
#endif
