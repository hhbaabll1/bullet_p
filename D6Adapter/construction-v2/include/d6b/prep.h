#ifndef D6B_PREP_H
#define D6B_PREP_H

#include <d6adapter/prep.h>

#ifdef __cplusplus
extern "C" {
#endif

#define D6B_ABI_V2 UINT32_C(0x00020000)
#define D6B_ENTRY "d6b_query"
enum {
    D6B_DRIVE=1, D6B_HARD, D6B_LIMIT, D6B_LINEAR3,
    D6B_D6_LOCK, D6B_D6_LIMIT, D6B_D6_DRIVE
};

/* The query table is V2. Inputs and batches retain their existing V1 layout
   and version. Use defaults for the chosen family before editing fields.
   axis is 0..2 for DRIVE, HARD and LIMIT, zero for the other four.
   All families take signed world COM poses and joint frames relative to COM.

   DRIVE       Free axis, target position/velocity, stiffness/damping, force
               limit, acceleration and limits_are_forces. No output_force.
   HARD        Locked axis only.
   LIMIT       Limited axis, strict lower < upper, restitution, threshold.
   LINEAR3     Three axes and limits_are_forces, including soft limits.
   D6_LOCK     LINEAR3 plus angular_locked and extended_limits.
   D6_LIMIT    D6_LOCK plus angular_limited and the twist, swing and pyramid
               limits, including cone_enabled and pyramid_enabled.
   D6_DRIVE    Full V1 descriptor, including mass scales and solver options.

   Keep every field outside the family at its default bit pattern. The first
   three families infer masks and row IDs from the selected axis and source
   order. Raw force limits are not time-scaled. No solver policy is executed.
   All buffers belong to the caller. Errors leave outputs untouched. */
typedef struct {
    uint32_t version,size,input_bytes,batch_bytes,max_rows;
    /* The selected original family's maximum, or zero for an unknown ID. */
    uint32_t (*capacity)(uint32_t family);
    D6Status (*defaults)(uint32_t family,uint32_t axis,D6InputV1* out,uint32_t bytes);
    /* Caller capacity is 0..20 irrespective of family. Zero is sufficient
       for a legal empty batch. The output storage is always a full V1 batch. */
    D6Status (*prepare)(uint32_t family,uint32_t axis,const D6InputV1* in,uint32_t bytes,
                        D6BatchV1* out,uint32_t out_bytes,uint32_t row_capacity);
} D6BApiV2;

typedef D6Status (*D6BQueryFn)(uint32_t version,uint32_t bytes,D6BApiV2* out);
#if defined(__GNUC__) || defined(__clang__)
__attribute__((visibility("default")))
#endif
D6Status d6b_query(uint32_t version,uint32_t bytes,D6BApiV2* out);

#ifdef __cplusplus
}
#endif
#endif
