#ifndef D6X_HOST_H
#define D6X_HOST_H
#include <d6x/api.h>
#ifdef __cplusplus
extern "C" {
#endif

/* These values select the coordinate system of desc.frame[i].
   The corresponding actor_in_com transform belongs to the endpoint. */
enum { D6X_FRAME_ACTOR=0, D6X_FRAME_COM=1, D6X_FRAME_WORLD=2 };
enum { D6X_PREVIEW=1, D6X_LAST_BATCH=2 };
enum { D6X_READ_SNAPSHOT=1, D6X_READ_REUSABLE=2 };
#define D6X_MAX_SUBSTEPS UINT32_C(65535)
enum { D6X_DISABLE=1, D6X_ENABLE=2, D6X_REPAIR=3, D6X_SLEEP=4,
       D6X_WAKE=5, D6X_CLEAR_CONTINUITY=6 };

typedef struct {
    uint32_t version, size;
    uint64_t id;                 /* Nonzero and unique within this world. */
    D6XHandle bodies[2];         /* 0 = fixed world. Not application pointers. */
    D6Pose actor_in_com[2];
    D6DescV1 desc;
    uint32_t frame_space[2], backend, reserved;
} D6XJointV2;

typedef struct {
    uint32_t version, size;
    uint64_t id, revision, completed, prepare_calls;
    uint32_t backend, enabled, broken, sleeping;
    uint32_t feedback_valid, batch_valid, host_flags, reserved;
    int32_t last_status;
    uint32_t cache_info_valid, captured, seeded;
    int32_t admission;
    uint32_t reserved2;
    double max_seed, break_force, break_torque;
    double force[2][3], torque[2][3]; /* COM, world axes, valid iff feedback_valid. */
    double host_linear_impulse[3], host_angular_impulse[3];
} D6XJointInfoV2;

/* Fixed physical substeps, no wall clock accumulator. Failure can follow
   completed substeps. The original host has no whole-step rollback. */
typedef struct {
    uint32_t version, size, substeps, reserved;
    double dt;                   /* Per substep, strictly positive. */
} D6XStepV2;

typedef struct {
    uint32_t version, size, scalar_bytes, joint_bytes;
    uint32_t info_bytes, step_bytes, max_rows, reserved;
    /* World, body and joint handles live on the binding thread. Create
       takes (session,world,...). Remaining operations take (world,joint,...)
       except step which only needs the world. */
    D6Status (*create)(D6XHandle,D6XHandle,const D6XJointV2*,uint32_t,D6XHandle*);
    D6Status (*destroy)(D6XHandle,D6XHandle);
    D6Status (*get)(D6XHandle,D6XHandle,D6XJointV2*,uint32_t);
    /* Atomic parameter + backend update. The id and endpoint binding stay fixed. */
    D6Status (*update)(D6XHandle,D6XHandle,const D6XJointV2*,uint32_t);
    D6Status (*reroute)(D6XHandle,D6XHandle,uint32_t backend);
    /* Only id and endpoints are consumed, other configuration must match get(). */
    D6Status (*rebind)(D6XHandle,D6XHandle,const D6XJointV2*,uint32_t);
    D6Status (*control)(D6XHandle,D6XHandle,uint32_t operation);
    D6Status (*thresholds)(D6XHandle,D6XHandle,double force,double torque);
    D6Status (*step)(D6XHandle,const D6XStepV2*,uint32_t);
    D6Status (*info)(D6XHandle,D6XHandle,D6XJointInfoV2*,uint32_t);
    D6Status (*frame)(D6XHandle,D6XHandle,uint32_t endpoint,uint32_t space,D6Pose*,uint32_t);
    /* Raw shader rows only. Count is checked against capacity before publication. */
    D6Status (*rows)(D6XHandle,D6XHandle,uint32_t sample,D6BatchV1*,uint32_t,uint32_t capacity);
    D6Status (*plan)(D6XHandle,D6XHandle,D6PolicyPlanV1*,uint32_t);
    /* Separate observation from reusable history. No application of impulses. */
    D6Status (*impulses)(D6XHandle,D6XHandle,uint32_t sample,D6CacheV1*,uint32_t);
} D6XHostV2;
#ifdef __cplusplus
}
#endif
#endif
