#ifndef D6OC_CACHE_H
#define D6OC_CACHE_H
#include <d6x/original.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6OC_EXT_CACHE UINT32_C(0x4f433032)
/* A single worker read. Only the original object's committed history is
   visible. The masks are indexed by prepared row and include zero seeds. */
typedef struct {
    int32_t axis;
    uint32_t kind;
    D6Vec3 linear0,angular0,linear1,angular1;
    float position,velocity;
} D6OCSourceV2;
typedef struct {
    uint32_t version,size;
    uint64_t id,revision,world_substep,snapshot_substep,cache_substep;
    uint32_t world_flags,joint_options,rows_valid,snapshot_valid,cache_valid;
    uint32_t source_count,prepared_count,had_history;
    int32_t admission,capture; /* D6_REUSE_* values when cache_valid */
    uint32_t applied[2],nonzero[2];
    float dt;
    D6OCSourceV2 source[D6PREP_MAX_ROWS];
    D6CandidateV1 candidate; /* only valid on Ready */
} D6OCHistoryV2;
typedef struct {
    uint32_t version,size,history_bytes;
    D6Status (*read)(D6XHandle world,uint64_t joint,D6OCHistoryV2*,uint32_t bytes);
    /* Native joint-local invalidation includes transient feedback and the
       snapshot. Does not edit parameters, enabled state or persistent break. */
    D6Status (*discard)(D6XHandle world,uint64_t joint);
} D6OCCacheV2;
#ifdef __cplusplus
}
#endif
#endif
