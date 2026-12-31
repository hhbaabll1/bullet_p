#ifndef D6C_HOST_H
#define D6C_HOST_H
#include <d6r/host.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6C_ABI_V2 UINT32_C(0x00020000)
#define D6C_EXT_HOST UINT32_C(0x4436430A)
enum { D6C_SNAPSHOT=1, D6C_CACHE=2, D6C_APPLY=4 };
/* reuse_flags: explicit D6_REUSE_ALLOW_*, kinematic and contact policy bits.
   The live preparation supplies SINGLE_STAGE, WARM_START and STORED_DELTA. */
typedef struct { uint32_t version,size,flags,reuse_flags; } D6COptionsV2;
typedef struct {
    uint32_t version,size,route,backend,native_float,cpu,position_iterations,velocity_iterations;
    uint32_t had_history,position_seed_rows,velocity_seed_rows,nonzero_seed_rows;
    D6ReuseResult admission,capture;
    D6ReuseContextV1 context;
    D6CandidateV1 candidate;
    uint32_t active_count,source_count,clamped_rows,reserved;
    double seed[D6PREP_MAX_ROWS];
} D6CReportV2;
typedef struct {
    uint32_t version,size;
    D6ReuseContextV1 context;
    D6PolicyPlanV1 plan;
    D6PResultV2 map;
} D6CSnapshotV2;
typedef struct {
    uint32_t version,size,options_bytes,report_bytes,snapshot_bytes,scalar_bytes;
    D6Status (*configure)(D6XHandle world,D6XHandle joint,const D6COptionsV2*,uint32_t);
    D6Status (*report)(D6XHandle,D6XHandle,D6CReportV2*,uint32_t);
    D6Status (*snapshot)(D6XHandle,D6XHandle,D6CSnapshotV2*,uint32_t);
    D6Status (*clear)(D6XHandle,D6XHandle);
} D6CHostV2;
#ifdef __cplusplus
}
#endif
#endif
