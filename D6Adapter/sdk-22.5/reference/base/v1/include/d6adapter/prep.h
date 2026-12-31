#ifndef D6ADAPTER_PREP_H
#define D6ADAPTER_PREP_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define D6PREP_ABI_V1 UINT32_C(0x00010000)
#define D6PREP_MAX_ROWS 20u
#define D6PREP_ENTRY "d6prep_query"
typedef int32_t D6Status;
enum {
    D6_OK=0, D6_INVALID=1, D6_ABI_MISMATCH=2, D6_BUFFER_SIZE=3, D6_CAPACITY=4,
    D6_SOURCE_REJECTED=5, D6_INTERNAL=6, D6_NOT_LOADED=7, D6_BUSY=8,
    D6_OPEN_FAILED=9, D6_ENTRY_MISSING=10, D6_CLOSE_FAILED=11, D6_UNSUPPORTED=12
};
enum { D6_FREE, D6_LIMITED, D6_LOCKED };
enum { D6_LEGACY, D6_SWING_TWIST, D6_SLERP };
enum { D6_PRE_LEGACY, D6_PRE_SORT, D6_PRE_ORTHOGONAL, D6_PRE_IMPROVED_SLERP };
enum {
    D6_ROW_DRIVE, D6_ROW_UPPER, D6_ROW_LOWER, D6_ROW_LINEAR_LOCK, D6_ROW_ANGULAR_LOCK,
    D6_ROW_ANGULAR_LOWER, D6_ROW_ANGULAR_UPPER, D6_ROW_CONE, D6_ROW_PYRAMID_LOWER,
    D6_ROW_PYRAMID_UPPER, D6_ROW_ANGULAR_DRIVE, D6_ROW_SLERP, D6_ROW_DISTANCE
};
enum {
    D6_SPRING=1, D6_ACCELERATION=2, D6_RESTITUTION=4, D6_KEEP_BIAS=8,
    D6_OUTPUT_FORCE=16, D6_DRIVE_LIMIT=32, D6_ANGULAR=64
};

typedef struct { float x,y,z; } D6Vec3;
typedef struct { float x,y,z,w; } D6Quat;
typedef struct { D6Vec3 p; D6Quat q; } D6Pose;
typedef struct { float linear0,angular0,linear1,angular1; } D6MassScale;
typedef struct { float stiffness,damping,restitution,bounce_threshold; } D6Limit;
typedef struct {
    float stiffness,damping,force_limit;
    uint32_t acceleration,output_force;
} D6Drive;
typedef struct {
    uint32_t motion;
    float target_position,target_velocity,lower,upper;
    D6Drive drive;
    D6Limit limit;
} D6LinearAxis;

typedef struct {
    D6Pose frame[2];                 /* Relative to each COM. */
    D6LinearAxis axis[3];
    D6MassScale mass_scale;
    uint32_t angular_locked,angular_limited,extended_limits,limits_are_forces;
    float twist_lower,twist_upper,swing_y,swing_z;
    D6Limit twist_limit,swing_limit;
    uint32_t cone_enabled,pyramid_enabled;
    float pyramid_y_lower,pyramid_y_upper,pyramid_z_lower,pyramid_z_upper;
    D6Limit pyramid_limit;
    uint32_t angular_config;
    D6Drive twist,swing,swing1,swing2,slerp;
    D6Quat angular_target;
    D6Vec3 angular_velocity;
    uint32_t distance_enabled,linear_intervals_enabled;
    float distance,tolerance_length;
    D6Limit distance_limit;
    /* Source policies. Raw row production does not execute solver policies. */
    uint32_t preprocessing,allow_pair_reduction,omit_zero_equalities;
    uint32_t allow_small_spring,allow_small_scaled_response;
} D6DescV1;

typedef struct {
    uint32_t version,size;
    D6DescV1 desc;
    D6Pose body[2];                  /* Signed world COM poses. */
} D6InputV1;
typedef struct {
    D6Vec3 linear0,angular0,linear1,angular1;
    float geometric_error,velocity_target,min_impulse,max_impulse;
    float mod0,mod1;                 /* k,d for spring. For bounce: restitution, threshold. Ignore unused modifiers. */
    uint32_t flags,solve_hint;
    int32_t axis;
    uint32_t kind;
} D6RowV1;
typedef struct {
    uint32_t version,size,count,locked,limited,driving;
    D6MassScale mass_scale;
    D6Vec3 anchor[2],body0_world_offset;
    /* Row i is source i. (i, kind, axis) identifies each row, including
       coupled axis -1. Endpoint 1 has the raw source sign. Only [0,count)
       is valid. Do not sort, merge or negate before taking a raw snapshot. */
    D6RowV1 rows[D6PREP_MAX_ROWS];
} D6BatchV1;

/* Exact V1 layout. Caller owns all buffers. No partial writes on error. */
typedef D6Status (*D6DefaultsFn)(D6InputV1*,uint32_t);
typedef D6Status (*D6PrepareFn)(const D6InputV1*,uint32_t,D6BatchV1*,uint32_t,uint32_t);
/* Optional capability. Only that exact prepare function is pure for V1
   raw rows at unchanged FP settings. Does not include policy or solver state. */
#define D6PURE_ENTRY "d6pure_query"
typedef D6PrepareFn (*D6PureQueryFn)(uint32_t version);
#if defined(D6PREP_EXPORTS)
__attribute__((visibility("default")))
#endif
D6PrepareFn d6pure_query(uint32_t version);
typedef struct {
    uint32_t version,size,input_bytes,batch_bytes,row_bytes,scalar_bytes,max_rows,reserved;
    char source_revision[41];
    D6DefaultsFn defaults;
    D6PrepareFn prepare;
} D6PrepApiV1;
typedef D6Status (*D6QueryFn)(uint32_t version,uint32_t bytes,D6PrepApiV1* out);
#if defined(D6PREP_EXPORTS)
__attribute__((visibility("default")))
#endif
D6Status d6prep_query(uint32_t version,uint32_t bytes,D6PrepApiV1* out);

#ifdef __cplusplus
}
#endif
#endif
