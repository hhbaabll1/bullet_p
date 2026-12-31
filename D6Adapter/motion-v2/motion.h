#pragma once
#include <d6adapter/prep.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6Y_VERSION 0x20001u
enum {D6Y_CONTINUE=0,D6Y_RESTART=1};
enum {D6Y_TINY=71,D6Y_CONTRADICTORY=72,D6Y_NONFINITE=73};
typedef struct {
    D6Pose pose;
    D6Vec3 linear,angular,force,torque,inverse_inertia;
    float inverse_mass; /* zero for fixed bodies. COM frame, principal inertia. */
} D6YBody;
typedef struct { uint32_t a,b; D6DescV1 raw; } D6YJoint;
typedef struct {
    uint32_t version,size,body_count,joint_count;
    float dt;
    uint32_t positions,velocities,restart;
    const D6YBody* bodies;
    const D6YJoint* joints;
    uint32_t dynamic_first; /* stable dynamic/dynamic before fixed/dynamic */
} D6YStep;
typedef struct {
    D6Pose pose;
    D6Vec3 free_linear,free_angular;       /* loaded, before rows */
    D6Vec3 position_linear,position_angular; /* physical velocities for integration */
    D6Vec3 linear,angular;                /* end velocity for the next step */
    D6Vec3 position_state,velocity_state; /* angular solver deltas before sqrt inertia */
    D6Vec3 position_delta,velocity_delta; /* linear solver deltas */
} D6YState;
typedef struct {
    D6Vec3 linear0,linear1,angular0,angular1; /* angular vectors in packed coordinates */
    float rhs,unbiased,velocity_multiplier,impulse_multiplier,lower,upper;
    float position_impulse,velocity_impulse;
} D6YPacked;
typedef struct {
    uint32_t source_count,count;
    float mass0,mass1,inertia0,inertia1; /* positive scales for both endpoints */
    D6YPacked rows[D6PREP_MAX_ROWS];
} D6YTrace;
typedef struct {
    uint32_t version,size,body_bytes,joint_bytes,step_bytes,state_bytes,trace_bytes;
    D6Status (*defaults)(D6DescV1*,uint32_t bytes);
    /* All capacities are element counts. Trace may be null with capacity 0.
       Failure leaves both supplied buffers unchanged. No implicit warm start. */
    D6Status (*step)(const D6YStep*,uint32_t bytes,D6YState*,uint32_t,D6YTrace*,uint32_t);
} D6YApi;
__attribute__((visibility("default"))) D6Status d6y_query(uint32_t version,uint32_t bytes,D6YApi* api);
#ifdef __cplusplus
}
#endif
