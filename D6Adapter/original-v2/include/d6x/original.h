#ifndef D6X_ORIGINAL_H
#define D6X_ORIGINAL_H
#include <d6x/api.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Linux FP32 original extension. All input structs begin with version,size.
   IDs are selected by the caller, nonzero and local to one world. Endpoint
   zero names Bullet's fixed body. The client owns all returned byte buffers. */
enum { D6O_RESTART=1u<<0, D6O_WARM=1u<<1, D6O_STORED=1u<<2, D6O_SCALED=1u<<3,
 D6O_MIXED=1u<<4, D6O_PREPARED=1u<<5, D6O_BASIS_CHANGE=1u<<6, D6O_ISLANDS=1u<<7,
 D6O_CONTACTS=1u<<8, D6O_KINEMATIC_CONTACTS=1u<<9, D6O_TORSION=1u<<10,
 D6O_CONTACT_MOTION=1u<<11, D6O_ANISOTROPIC=1u<<12, D6O_ANISOTROPIC_ROLLING=1u<<13,
 D6O_ROLLBACK=1u<<14, D6O_KINEMATIC_ANCHORS=1u<<15, D6O_MOVING=1u<<16, D6O_MOVING_MIXED=1u<<17 };
enum { D6O_SPHERE=1,D6O_BOX=2,D6O_PLANE=3 };
enum { D6O_KINEMATIC=1,D6O_NEVER_SLEEP=2,D6O_SLIDING_ANISO=4,D6O_ROLLING_ANISO=8 };
enum { D6O_POSE=1,D6O_VELOCITY=2,D6O_FORCE=3,D6O_IMPULSE=4,D6O_CLEAR=5,
 D6O_WAKE=6,D6O_SLEEP=7,D6O_KINEMATIC_TARGET=8,D6O_MASS=9 };
enum { D6O_D6=1,D6O_P2P=2,D6O_NATIVE_P2P=3 };
enum { D6O_SNAPSHOT=1,D6O_FEEDBACK=2,D6O_CACHE=4 };
enum { D6O_ENABLE=1,D6O_DISABLE=2,D6O_RESET_BREAK=3,D6O_SET_QUAT=4,D6O_CLEAR_QUAT=5 };
enum { D6O_DISCONNECTED=19,D6O_NO_BODY=20 };
enum { D6O_CONTEXT_MASK=(1u<<18)-1, D6O_GYRO_EXPLICIT=2, D6O_GYRO_WORLD=4,D6O_GYRO_BODY=8 };
enum { D6O_TWO_FRICTION_AXES=16,D6O_CACHE_FRICTION_AXES=32,D6O_SIMD=256 };
typedef struct {
 uint32_t version,size,flags,reserved;
 int32_t position_iterations,velocity_iterations,solver_mode,iterations;
 D6Vec3 gravity;
 float erp,erp2,cfm,friction_erp,friction_cfm,restitution_threshold;
 uint32_t split_impulse;
} D6OWorld;
typedef struct {
 uint32_t version,size;
 uint64_t id;
 uint32_t shape,flags;
 D6Vec3 dimensions; /* radius in x, box half extents, or plane normal */
 float plane_constant,mass;
 D6Vec3 inertia;
 D6Pose pose;
 D6Vec3 linear,angular;
 int32_t group,mask,gyro;
 float friction,rolling,spinning,restitution,linear_damping,angular_damping,ccd_threshold,ccd_radius;
 D6Vec3 anisotropy;
} D6OBody;
typedef struct {
 uint32_t version,size;
 uint64_t id;
 uint32_t action,reserved;
 D6Pose pose;
 D6Vec3 linear,angular;
 float mass;
 D6Vec3 inertia;
} D6OChange;
typedef struct {
 uint32_t version,size;
 uint64_t id;
 D6Pose pose,interpolation;
 D6Vec3 linear,angular,force,torque,interpolation_linear,interpolation_angular;
 float inverse_mass;
 D6Vec3 inverse_inertia;
 int32_t activation;
 D6Vec3 basis[3]; /* world basis, columns */
 uint32_t motion_valid,integrated;
 D6Vec3 position_linear,position_angular,final_linear,final_angular;
 uint64_t motion_substep;
} D6OState;
typedef struct {
 uint32_t version,size;
 uint64_t id,bodies[2];
 uint32_t kind,disable_collision,options,reserved;
 D6DescV1 desc;
 float break_force,break_torque;
 D6Vec3 pivot[2];
 uint32_t use_world_erp;
 float erp,damping,clamp;
} D6OJoint;
typedef struct {
 float response,initial_speed,position_rhs,velocity_rhs,inverse_diagonal,cfm,lower,upper,position_impulse,velocity_impulse;
} D6ODiagnostic;
typedef struct {
 D6Vec3 force,torque,offset;
 float dt;
 uint32_t rows;
 uint64_t substep;
} D6OFeedback;
typedef struct {
 D6Vec3 position_impulse,velocity_impulse,offset[2],linear[2],angular[2],force[2],torque[2];
 float dt;
 uint64_t substep;
} D6OP2PResult;
typedef struct {
 uint32_t version,size;
 uint64_t id,revision;
 uint32_t kind,enabled,broken,quaternion_valid;
 D6Quat quaternion[2];
 uint32_t rows_valid,source_count,count,omitted;
 D6RowV1 source[20],prepared[20];
 int32_t origin[20],index[20];
 float weights[20][20];
 D6ODiagnostic diag[20];
 uint32_t snapshot_valid,cache_valid,feedback_valid,event_valid,p2p_valid;
 float source_position[20],source_velocity[20],snapshot_dt;
 uint64_t snapshot_substep,snapshot_revision;
 D6OFeedback feedback,event;
 float force_threshold,torque_threshold;
 uint32_t force_exceeded,torque_exceeded;
 uint64_t cache_substep;
 uint32_t had_history,position_seed_rows,velocity_seed_rows;
 int32_t admission,capture;
 D6CandidateV1 candidate;
 D6OP2PResult p2p;
 uint32_t locked,limited,driving;
} D6OResult;
typedef struct {
 uint32_t version,size;
 float dt,fixed_dt;
 int32_t max_substeps;
 uint32_t reserved;
} D6OStep;
typedef struct {
 uint32_t version,size;
 int32_t requested;
 uint32_t position_phases,velocity_phases,manifolds,contacts;
 uint64_t completed,total;
} D6OStats;
typedef struct {
 uint32_t version,size;
 uint64_t bodies[2];
 float motion[2];
 D6Vec3 tangent[2];
} D6OConveyor;
typedef struct {
 uint32_t version,size,world_bytes,body_bytes,joint_bytes,state_bytes,result_bytes,step_bytes,stats_bytes,change_bytes,conveyor_bytes,scalar_bytes;
 D6Status (*defaults)(D6OWorld*,uint32_t,D6OBody*,uint32_t,D6OJoint*,uint32_t);
 D6Status (*create)(D6XHandle session,const D6OWorld*,uint32_t,D6XHandle*);
 D6Status (*destroy)(D6XHandle world);
 D6Status (*configure)(D6XHandle,const D6OWorld*,uint32_t);
 D6Status (*add_body)(D6XHandle,const D6OBody*,uint32_t);
 D6Status (*remove_body)(D6XHandle,uint64_t);
 D6Status (*change)(D6XHandle,const D6OChange*,uint32_t);
 D6Status (*state)(D6XHandle,uint64_t,D6OState*,uint32_t);
 D6Status (*add_joint)(D6XHandle,const D6OJoint*,uint32_t);
 D6Status (*remove_joint)(D6XHandle,uint64_t);
 D6Status (*update)(D6XHandle,const D6OJoint*,uint32_t);
 D6Status (*control)(D6XHandle,uint64_t,uint32_t,const D6Quat* pair,uint32_t count);
 D6Status (*result)(D6XHandle,uint64_t,D6OResult*,uint32_t);
 D6Status (*step)(D6XHandle,const D6OStep*,uint32_t,D6OStats*,uint32_t);
 D6Status (*last_error)(D6XHandle,char*,uint32_t);
 D6Status (*conveyor)(D6XHandle,const D6OConveyor*,uint32_t);
 D6Status (*get_joint)(D6XHandle,uint64_t,D6OJoint*,uint32_t);
 D6Status (*get_world)(D6XHandle,D6OWorld*,uint32_t);
 uint32_t supported_context_flags,max_rows;
} D6XOriginalV2;
#ifdef __cplusplus
}
#endif
#endif
