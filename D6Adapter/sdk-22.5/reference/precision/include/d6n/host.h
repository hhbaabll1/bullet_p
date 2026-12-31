#ifndef D6N_HOST_H
#define D6N_HOST_H
#include <d6x/host.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6N_EXT_HOST UINT32_C(0x44364e04)
#define D6N_ABI_V2 D6X_ABI_V2
enum { D6N_EXACT=1u };
enum { D6N_CURRENT=0, D6N_REQUIRE_FP32=1, D6N_REQUIRE_FP64=2 };
/* BREAK_THRESHOLD is native host storage. PHASE_BREAK is its separate
   FP32 TwoPhase comparison, including the source max-finite sentinel.
   DT reports both the actual host step and the source time. */
enum { D6N_PARAMETER=0, D6N_FRAME, D6N_RAW_ROW, D6N_METRIC, D6N_PLAN,
       D6N_POLICY_COEFFICIENT, D6N_PROJECTED_CACHE, D6N_PHASE_BREAK,
       D6N_BODY,
       D6N_HOST_IMPULSE, D6N_FEEDBACK, D6N_BREAK_THRESHOLD, D6N_DT,
       D6N_DOMAIN_COUNT };
/* Numeric carrier only. Existing create/update/rebind own semantic validation.
   No sign canonicalization, renormalization or frame change during conversion. */
typedef struct { double x,y,z; } D6NVec3;
typedef struct { double x,y,z,w; } D6NQuat;
typedef struct { D6NVec3 p; D6NQuat q; } D6NPose;
typedef struct { double linear0,angular0,linear1,angular1; } D6NMassScale;
typedef struct { double stiffness,damping,restitution,bounce_threshold; } D6NLimit;
typedef struct {
    double stiffness,damping,force_limit;
    uint32_t acceleration,output_force;
} D6NDrive;
typedef struct {
    uint32_t motion;
    double target_position,target_velocity,lower,upper;
    D6NDrive drive;
    D6NLimit limit;
} D6NLinearAxis;

typedef struct {
    D6NPose frame[2];                 /* Relative to each COM. */
    D6NLinearAxis axis[3];
    D6NMassScale mass_scale;
    uint32_t angular_locked,angular_limited,extended_limits,limits_are_forces;
    double twist_lower,twist_upper,swing_y,swing_z;
    D6NLimit twist_limit,swing_limit;
    uint32_t cone_enabled,pyramid_enabled;
    double pyramid_y_lower,pyramid_y_upper,pyramid_z_lower,pyramid_z_upper;
    D6NLimit pyramid_limit;
    uint32_t angular_config;
    D6NDrive twist,swing,swing1,swing2,slerp;
    D6NQuat angular_target;
    D6NVec3 angular_velocity;
    uint32_t distance_enabled,linear_intervals_enabled;
    double distance,tolerance_length;
    D6NLimit distance_limit;
    /* Source policies. Raw row production does not execute solver policies. */
    uint32_t preprocessing,allow_pair_reduction,omit_zero_equalities;
    uint32_t allow_small_spring,allow_small_scaled_response;
} D6NDescV2;


typedef struct {
    D6NVec3 linear0,angular0,linear1,angular1;
    double geometric_error,velocity_target,min_impulse,max_impulse;
    double mod0,mod1;                 /* k,d for spring. For bounce: restitution, threshold. Ignore unused modifiers. */
    uint32_t flags,solve_hint;
    int32_t axis;
    uint32_t kind;
} D6NRowV2;
typedef struct {
    uint32_t version,size,count,locked,limited,driving;
    D6NMassScale mass_scale;
    D6NVec3 anchor[2],body0_world_offset;
    /* Row i is source i. (i, kind, axis) identifies each row, including
       coupled axis -1. Endpoint 1 has the raw source sign. Only [0,count)
       is valid. Do not sort, merge or negate before taking a raw snapshot. */
    D6NRowV2 rows[D6PREP_MAX_ROWS];
} D6NBatchV2;
typedef struct {
    uint32_t version, size;
    uint64_t id;                 /* Nonzero and unique within this world. */
    D6XHandle bodies[2];         /* 0 = fixed world. Not application pointers. */
    D6NPose actor_in_com[2];
    D6NDescV2 desc;
    uint32_t frame_space[2], backend, reserved;
} D6NJointV2;
typedef struct {
    uint32_t version,size,route,profile,reserved;
} D6NRequestV2;
typedef struct {
    uint32_t version,size,route,backend,scalar_bytes,domain_bytes[D6N_DOMAIN_COUNT];
    /* Solver behavior is not selected by the conversion API. use native_float
       in D6CReportV2 to resolve runtime TGS storage on a particular step. */
    uint32_t integration_bytes,checkpoint_body_bytes,checkpoint_source_bytes;
    /* Last two fields are requirements, not a sample of the calling CPU. */
    uint32_t feedback_carrier_bytes,source_dt_bytes,round_nearest,gradual_underflow;
} D6NContractV2;
typedef struct {
    uint32_t version,size,scalar_bytes,backend;
    double position[2][3],rotation[2][4],linear_velocity[2][3],angular_velocity[2][3];
    double inverse_mass[2],inverse_inertia[2][3];
    D6XJointInfoV2 info;
} D6NStateV2;
typedef struct {
    uint32_t version,size,domain,bytes;
    double represented,source_dt; /* source_dt only for D6N_DT */
    uint32_t rounded,source_dt_rounded;
} D6NValueV2;
typedef struct {
    uint32_t version,size,scalar_bytes,joint_bytes,batch_bytes,state_bytes;
    /* 'require' profiles are capability checks, never a persistent world toggle. */
    D6Status (*contract)(const D6NRequestV2*,uint32_t,D6NContractV2*,uint32_t);
    D6Status (*project)(uint32_t domain,double value,uint32_t flags,D6NValueV2*,uint32_t);
    D6Status (*encode)(const D6NJointV2*,uint32_t,uint32_t flags,D6XJointV2*,uint32_t);
    D6Status (*decode)(const D6XJointV2*,uint32_t,D6NJointV2*,uint32_t);
    /* Only [0,count) is read. Inactive mod0/mod1 are neither read nor validated. */
    D6Status (*widen)(const D6BatchV1*,uint32_t,D6NBatchV2*,uint32_t);
    /* Live host COM pose as stored by Bullet (rotation reconstructed from
       its basis), local inverse principal inertia, zero motion for world. */
    D6Status (*inspect)(D6XHandle,D6XHandle,D6NStateV2*,uint32_t);
} D6NHostV2;
#ifdef __cplusplus
}
#endif
#endif
