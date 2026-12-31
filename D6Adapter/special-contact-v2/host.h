#ifndef D6S_HOST_H
#define D6S_HOST_H
#include <d6x/host.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6S_ABI_V2 UINT32_C(0x00020000)
enum {
    D6S_SLIDE=1,        /* permit anisotropic sliding */
    D6S_TORSION=2,      /* Bullet material rolling + spinning */
    D6S_ROLLING=4,      /* additionally permit anisotropic rolling */
    D6S_GYRO=8,         /* use Bullet gyro flags on shared TGS bodies */
    D6S_COLD=16,        /* skip incoming PATCH anchor history */
    D6S_ALL=31
};
enum {
    D6S_NONE, D6S_OPTIONS, D6S_PERMISSION, D6S_MATERIAL, D6S_CONVEYOR,
    D6S_TANGENCY, D6S_GRAM, D6S_ENDPOINT, D6S_RESPONSE, D6S_RUNTIME,
    D6S_OVERFLOW, D6S_ROUTE
};
/* Counts across all physical substeps. Impulse peaks include intermediate
   iterations. Native PATCH torsional rows are not included in spin_rows. */
typedef struct {
    uint32_t version,size,flags,reason;
    uint64_t substeps,patch_pairs,cold_pairs,slide_patches,rolling_pairs;
    uint64_t roll_rows,spin_rows,omitted_axes,updates,gyro_bodies;
    double peak_roll,peak_spin,peak_bound,peak_gyro;
} D6SReportV2;
#if D6_HOST_BYTES==8
#define d6s_step d6s_step_f64
#elif D6_HOST_BYTES==4
#define d6s_step d6s_step_f32
#else
#error "Use D6B::Host_double or D6B::Host_float"
#endif
D6Status d6s_step(const D6XHostV2*,D6XHandle,const D6XStepV2*,uint32_t,
                  uint32_t flags,D6SReportV2*,uint32_t);
#ifdef __cplusplus
}
#endif
#endif
