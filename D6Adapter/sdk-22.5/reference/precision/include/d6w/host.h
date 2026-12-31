#ifndef D6W_HOST_H
#define D6W_HOST_H
#include <d6c/host.h>
#include <d6j/host.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6W_ABI_V2 D6X_ABI_V2
#define D6W_EXT_HOST UINT32_C(0x44365707)
typedef struct {
    uint32_t version,size,policy,cache_bytes,phases,count,source_count,candidate_count;
    uint32_t position_clamped,velocity_clamped,basis_inverted,prepared_rows_reused;
    uint32_t prepared_basis_changed,moving_basis_predicted,legacy_snapshot,legacy_candidate;
    D6ReuseResult admission,capture;
    uint32_t position_seed_rows,velocity_seed_rows;
    double condition,dt;
    /* Snapshot in active and source order. Slots 0=single,1=position,2=velocity.
       A live read returns the just-finished sample, replay the input sample. */
    double active[3][D6PREP_MAX_ROWS],source[3][D6PREP_MAX_ROWS],filtered[3][D6PREP_MAX_ROWS];
    /* Current active order. Slots 0=position,1=velocity (also single).
       Seeds are actual live injections. Replay never applies a seed. */
    double candidate[2][D6PREP_MAX_ROWS],seed[2][D6PREP_MAX_ROWS];
} D6WTraceV2;
typedef struct {
    uint32_t version,size,policy,reserved;
    double dt;
    D6PolicyPlanV1 before,after;
    D6ReuseContextV1 old_context,next_context;
    D6PInputV2 total;
} D6WReplayV2;
typedef struct {
    uint32_t version,size,scalar_bytes,trace_bytes,replay_bytes;
    /* Use on a D6J joint. Same flags as D6C. Changing cache families invalidates history. */
    D6Status (*configure)(D6XHandle,D6XHandle,const D6COptionsV2*,uint32_t);
    D6Status (*read)(D6XHandle,D6XHandle,D6WTraceV2*,uint32_t);
    /* D6_OK means the policy was evaluated. Only READY publishes a trace. */
    D6Status (*replay)(D6XHandle,const D6WReplayV2*,uint32_t,D6WTraceV2*,uint32_t,D6ReuseResult*);
} D6WHostV2;
#ifdef __cplusplus
}
#endif
#endif
