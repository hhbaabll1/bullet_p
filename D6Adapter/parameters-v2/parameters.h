#pragma once
#include <d6x/original.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6U_EXT_PARAMETERS UINT32_C(0x44365532)
/* Snapshot of a proposed setter input, not a simulation sample. body poses
   are the current, unsigned COM poses just like the original setParameters.
   Do not feed input.desc back to set_parameters: submit the raw descriptor. */
typedef struct D6UPreviewV2 {
    uint32_t version,size;
    uint64_t id,revision;
    D6InputV1 input;
    uint32_t locked,limited,driving,count;
    D6RowV1 rows[D6PREP_MAX_ROWS];
} D6UPreviewV2;
typedef struct D6UParametersV2 {
    uint32_t version,size,descriptor_bytes,preview_bytes;
    /* Query and update operate on a D6O world, on its owner thread.
       A failed query leaves the caller's buffer untouched. */
    D6Status (*preview)(D6XHandle world,uint64_t joint,const D6DescV1* raw,uint32_t bytes,
                        D6UPreviewV2* output,uint32_t output_bytes);
    /* Like the native setter, an explicit resubmission is a new revision.
       Use D6XOriginalV2.update for idempotent whole-configuration edits. */
    D6Status (*set_parameters)(D6XHandle world,uint64_t joint,const D6DescV1* raw,uint32_t bytes);
} D6UParametersV2;
#ifdef __cplusplus
}
#endif
