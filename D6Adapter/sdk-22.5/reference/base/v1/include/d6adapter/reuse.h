#ifndef D6ADAPTER_REUSE_H
#define D6ADAPTER_REUSE_H
#include "policy.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Separate from D6Status. Only READY publishes an output. */
typedef int32_t D6ReuseResult;
enum {
    D6_REUSE_READY=0, D6_REUSE_INVALID_INPUT, D6_REUSE_UNSUPPORTED_PREPROCESSING,
    D6_REUSE_IDENTITY_CHANGED, D6_REUSE_NONCONSECUTIVE_STEP, D6_REUSE_PARAMETERS_CHANGED,
    D6_REUSE_TIME_STEP_CHANGED, D6_REUSE_SOLVER_POLICY_CHANGED, D6_REUSE_MASS_CHANGED,
    D6_REUSE_TOPOLOGY_CHANGED, D6_REUSE_BASIS_CHANGED, D6_REUSE_ROW_SEMANTICS_CHANGED,
    D6_REUSE_LIMIT_STATE_CHANGED, D6_REUSE_UNSUPPORTED_TRANSFORM, D6_REUSE_NO_HISTORY,
    D6_REUSE_EXTERNAL_POSE_CHANGED, D6_REUSE_SINGULAR_TRANSFORM,
    D6_REUSE_ILL_CONDITIONED_TRANSFORM, D6_REUSE_TRANSFORM_MISMATCH,
    D6_REUSE_PREPARED_LAYOUT_CHANGED
};
enum {
    D6_REUSE_SINGLE_STAGE=1u<<0, D6_REUSE_RESTART_VELOCITY=1u<<1,
    D6_REUSE_WARM_START=1u<<2, D6_REUSE_ALLOW_SCALED=1u<<3,
    D6_REUSE_STORED_DELTA=1u<<4, D6_REUSE_ALLOW_MIXED=1u<<5,
    D6_REUSE_ALLOW_PREPARED=1u<<6, D6_REUSE_ALLOW_BASIS_CHANGE=1u<<7,
    D6_REUSE_ALLOW_MOVING=1u<<8, D6_REUSE_ALLOW_MOVING_MIXED=1u<<9,
    D6_REUSE_KINEMATIC_ANCHORS=1u<<10, D6_REUSE_CONTACTS=1u<<11,
    D6_REUSE_KINEMATIC_CONTACTS=1u<<12, D6_REUSE_TORSIONAL_FRICTION=1u<<13,
    D6_REUSE_CONTACT_MOTION=1u<<14, D6_REUSE_ANISOTROPIC_FRICTION=1u<<15,
    D6_REUSE_ANISOTROPIC_ROLLING_FRICTION=1u<<16
};

/* Set version=D6PREP_ABI_V1 and size=sizeof(D6ReuseContextV1). The caller
   supplies nonzero lifetime IDs, revision, physical substep and both positive
   iteration counts. Change epoch after teleport, removal, failure or restore.
   Solver flags describe provenance and admission, never enable solver hooks. */
typedef struct {
    uint32_t version,size;
    uint64_t owner,epoch,revision,substep;
    float dt;
    uint32_t position_iterations,velocity_iterations,flags;
} D6ReuseContextV1;

/* Zero initialization means no history. Keep a successful result unchanged.
   plan.source.rows[i] identifies source_position[i] and source_velocity[i].
   Both arrays contain T^T times the actual active-row phase totals. */
typedef struct {
    uint32_t version,size,valid,prepared;
    D6ReuseContextV1 context;
    D6PolicyPlanV1 plan;
    float position[D6PREP_MAX_ROWS],velocity[D6PREP_MAX_ROWS];
    float source_position[D6PREP_MAX_ROWS],source_velocity[D6PREP_MAX_ROWS];
} D6CacheV1;

/* Seeds in CURRENT active order. Clamp masks use bit i for active row i.
   Prediction alone never applies impulses or advances simulation. */
typedef struct {
    uint32_t version,size,count,position_clamped,velocity_clamped;
    uint32_t basis_inverted,prepared_rows_reused,prepared_basis_changed,moving_basis_predicted;
    float basis_condition,prepared_basis_condition;
    uint64_t substep;
    float position[D6PREP_MAX_ROWS],velocity[D6PREP_MAX_ROWS];
} D6CandidateV1;

/* count == plan.active.count. Pass actual per-row accumulated impulses.
   For SINGLE_STAGE pass NULL position and the sole totals as velocity.
   For two phases both arrays are required unless count is zero. */
typedef D6ReuseResult (*D6CaptureFn)(const D6PolicyPlanV1*,const D6ReuseContextV1*,
                                    const float* position,const float* velocity,
                                    uint32_t count,D6CacheV1* out);
typedef D6ReuseResult (*D6PredictFn)(const D6CacheV1*,const D6PolicyPlanV1*,
                                    const D6ReuseContextV1*,D6CandidateV1* out);
typedef struct {
    uint32_t version,size,context_bytes,cache_bytes,candidate_bytes;
    D6CaptureFn capture;
    D6PredictFn predict;
} D6ReuseApiV1;

#ifdef __cplusplus
}
#endif
#endif
