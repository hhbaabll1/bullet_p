#pragma once
#include <d6x/original.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6H_EXT_HISTORY UINT32_C(0x44364832)
#define D6H_ABI_V2 UINT32_C(0x00020000)
enum {D6H_PGS=0, D6H_MATRIX_PGS=1, D6H_NEWTON=2};
enum {D6H_FAST=0, D6H_MULTIPLY=1};
enum {D6H_POSITION=0,D6H_VELOCITY=1};
enum {D6H_ORIGINAL=0,D6H_BACKEND=1};
enum {D6H_NO_CALL=36,D6H_FALLBACK=37};
typedef struct {
 uint32_t version,size,backend,assembly,reduce,capture;
 uint32_t custom_newton;
 int32_t line_search_iterations;
 float atol,rtol,armijo,pivot_tolerance,residual_tolerance,pgs_threshold;
} D6HOptions;
typedef struct {
 uint32_t full_rows,backend_rows,calls,failed;
 int32_t newton_status,newton_iterations;
 float newton_residual,initial_residual,threshold;
 uint32_t valid,solver_status;
} D6HPhase;
typedef struct {
 uint32_t version,size,backend,assembly;
 uint32_t fast,multiply,fallbacks,reduced_solves,pairs_removed,failed_reductions,rejected_candidates;
 uint32_t position_phases,velocity_phases,submitted;
 D6HPhase phase[2];
} D6HTrace;
typedef struct {
 uint32_t version,size,dimension;
 float a,rhs,lower,upper,seed,solution;
 int32_t dependency;
} D6HCell;
typedef struct {
 uint32_t version,size,options_bytes,trace_bytes,cell_bytes;
 D6Status (*create)(D6XHandle,const D6OWorld*,uint32_t,const D6HOptions*,uint32_t,D6XHandle*);
 D6Status (*trace)(D6XHandle,D6HTrace*,uint32_t);
 D6Status (*cell)(D6XHandle,uint32_t phase,uint32_t matrix,uint32_t i,uint32_t j,D6HCell*,uint32_t);
} D6HApiV2;
// Obtain D6X_EXT_ORIGINAL and D6H_EXT_HISTORY from this same client.
D6Status d6h_query(uint32_t version,uint32_t bytes,D6XApiV2*);
#ifdef __cplusplus
}
#endif
