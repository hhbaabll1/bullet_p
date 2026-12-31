#ifndef D6HF_FALLBACK_H
#define D6HF_FALLBACK_H
#include <d6h/history.h>
#define D6HF_EXT_FALLBACK UINT32_C(0x48464632)
#define D6HF_ABI_V2 UINT32_C(0x00020000)
#ifdef __cplusplus
extern "C" {
#endif
enum {D6HF_SPLIT=2};
enum {D6HF_NONE=0,D6HF_MATRIX=1,D6HF_SI=2,D6HF_SCALED_SI=3};
enum {D6HF_ACCEPTED=0,D6HF_BACKEND_FAILED=1,D6HF_REJECTED=2,D6HF_REDUCTION_FAILED=3,D6HF_ABORTED=4};
enum {D6HF_RECORD_LIMIT=512,D6HF_ROW_LIMIT=65536,D6HF_CELL_LIMIT=2097152};
typedef struct {
 uint32_t version,size;
 uint64_t generation;
 D6OStats stats;
 D6Status status;
 uint32_t backend,assembly,events,stored,dropped,missing_rows,missing_matrices;
 uint32_t fallbacks,scaled_fallbacks,failed_calls,rejected_candidates;
 uint32_t completed_call,capture;
} D6HFOutcome;
typedef struct {
 uint32_t version,size;
 uint64_t generation;
 uint32_t substep,group,phase,backend,assembly,bridge,scaled;
 uint32_t full_rows,backend_rows,calls,failed,removed,rejected,accepted;
 uint32_t fallback,route,reason,rows_valid,matrix_mask,budget;
 int32_t newton_status,linear_status,iterations,line_search;
 float initial_residual,residual,threshold,accepted_step,pgs_residual;
 uint32_t residual_valid,pgs_threshold_met;
 /* bridge==0 means a native group. Its optional split is a second backend
    call in the same event. The primary fields above always describe call 1. */
 uint32_t primary_ok,split,split_called,split_ok;
 int32_t split_status,split_linear_status,split_iterations;
 uint32_t split_residual_valid;
 float split_residual,split_threshold;
} D6HFEvent;
typedef struct {
 uint32_t version,size;
 uint64_t joint;
 int32_t local_row;
 float seed,proposed,applied,split_seed,split_proposed,split_applied;
} D6HFRow;
typedef struct {
 uint32_t version,size,outcome_bytes,event_bytes,row_bytes;
 D6Status (*outcome)(D6XHandle,D6HFOutcome*,uint32_t);
 D6Status (*event)(D6XHandle,uint64_t generation,uint32_t event_index,D6HFEvent*,uint32_t);
 D6Status (*row)(D6XHandle,uint64_t generation,uint32_t event_index,uint32_t row,D6HFRow*,uint32_t);
 D6Status (*cell)(D6XHandle,uint64_t generation,uint32_t event_index,uint32_t matrix,uint32_t i,uint32_t j,D6HCell*,uint32_t);
} D6HFApiV2;
#ifdef __cplusplus
}
#endif
#endif
