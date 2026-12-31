#include <d6t/host.h>
#include <d6c/host.h>
#pragma once
#include "adapter.hpp"
#include <vector>

class btPhysXTgsDynamicsWorld;
class btDiscreteDynamicsWorld;
class btPhysXArticulationDynamicsWorld;
class btPhysXArticulation;
class btPhysXD6Constraint;
namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif

class World;

enum class Axis : uint32_t { X, Y, Z, Twist, Swing1, Swing2 };
enum class Motion : uint32_t { Free=D6_FREE, Limited=D6_LIMITED, Locked=D6_LOCKED };
// Axis indexes locked/limited. Drive indexes the provider's driving mask (PxD6Drive).
enum class Drive : uint32_t { X=0, Y=1, Z=2, Swing=3, Twist=4, Slerp=5, Swing1=6, Swing2=7 };
enum class FrameSpace : uint32_t { Actor, Com, World };
enum class Backend : uint32_t { PGS, TGS };

D6Pose identityPose() noexcept;
struct Endpoint {
    btRigidBody* body;
    D6Pose actorInCom; // worldActor = worldCOM * actorInCom. A null body denotes world.
    Endpoint(btRigidBody* b=nullptr,D6Pose offset=identityPose()) : body(b),actorInCom(offset) {}
};

// Only createArticulation resolves tree links. Never supply a borrowed link
// view as an ordinary rigid body. The tree must stay registered until release.
class ArticulationEndpoint {
    friend class Joint;
    Endpoint rigid_;
    btPhysXArticulation* tree_=nullptr;
    int index_=-1;
public:
    ArticulationEndpoint(Endpoint rigid=Endpoint()) : rigid_(rigid) {}
    ArticulationEndpoint(btPhysXArticulation& tree,int link) : tree_(&tree),index_(link) {}
};

// One editable, versioned descriptor. Initialize through defaults, then edit a copy.
// Changes become visible only after successful create/update.
struct Parameters {
    uint32_t version=0;
    D6DescV1 desc={};
    FrameSpace space[2]={FrameSpace::Com,FrameSpace::Com};
    static D6Status defaults(const Session&,Parameters&) noexcept;
    D6Status setMotion(Axis,Motion) noexcept;
    D6Status getMotion(Axis,Motion&) const noexcept;
    D6Status setFrame(unsigned endpoint,FrameSpace,const D6Pose&) noexcept;
    D6Status setLinearLimit(Axis,float lower,float upper,const D6Limit&) noexcept;
    D6Status setTwistLimit(float lower,float upper,const D6Limit&) noexcept;
    D6Status setDistance(float radius,float toleranceLength,const D6Limit&) noexcept;
    D6Status setCone(float y,float z,const D6Limit&) noexcept;
    D6Status setPyramid(float yLower,float yUpper,float zLower,float zUpper,const D6Limit&) noexcept;
    D6Status setDrive(Drive,const D6Drive&) noexcept;
    D6Status getDrive(Drive,D6Drive&) const noexcept;
    D6Status setTarget(const D6Pose&,D6Vec3 linearVelocity,D6Vec3 angularVelocity) noexcept;
    D6Status setMassScale(const D6MassScale&) noexcept;
    void enableLinearLimits(bool intervals,bool distance) noexcept {
        desc.linear_intervals_enabled=intervals; desc.distance_enabled=distance;
    }
    void enableSwingLimits(bool cone,bool pyramid) noexcept {
        desc.cone_enabled=cone; desc.pyramid_enabled=pyramid;
    }
    void useExtendedLimits(bool enabled) noexcept { desc.extended_limits=enabled; }
    void useForceLimits(bool forces) noexcept { desc.limits_are_forces=forces; }
    D6Status setAngularMode(uint32_t mode) noexcept;
    // Descriptor check with identity bodies. Creation/update also resolve actual endpoints.
    D6Status validate(const Session&) const noexcept;
};

struct Capabilities {
    uint32_t version=D6PREP_ABI_V1,hostBytes=sizeof(btScalar),sourceBytes=sizeof(float);
    unsigned maxRows=D6PREP_MAX_ROWS,axisCount=6,driveCount=8;
    // links denotes createArticulation + extended TGS with a standard session.
    bool pgs=true,tgs=true,rigid=true,world=true,links=false;
    bool coordinateReferences=true;
    bool extendedAngles=true,customPreprocessing=false,twoPhaseRestart=false;
    bool exactZeroOmission=false,externalImpulseReuse=false,ordinaryPgsWarmStart=false;
    bool tinyScaledTypedPgs=false,tgsRowSeeds=false,storedImpulseDelta=false;
};
struct CacheInfo {
    D6ReuseResult admission=D6_REUSE_NO_HISTORY;
    unsigned captured=0,seeded=0;
    btScalar maxSeed=0;
};
D6Status capabilities(const Session&,Capabilities&) noexcept;

// Forces and moments at each endpoint COM. Impulses are signed world
// vectors over one completed physical substep, never solver warm starts.
struct ImpulseSample {
    uint64_t sequence=0,revision=0;
    Backend backend=Backend::PGS;
    btScalar dt=0;
    bool broken=false;
    btVector3 forceA,forceB,torqueA,torqueB;
    btVector3 linearImpulseA,linearImpulseB,angularImpulseA,angularImpulseB;
    btVector3 hostLinearImpulse,hostAngularImpulse;
};

struct JointInfo {
    bool enabled=false,sleeping=false;
    btScalar breakForce=0,breakTorque=0;
    uint64_t completed=0;
    uint64_t id=0,revision=0,prepareCalls=0;
    Backend backend=Backend::PGS;
    unsigned hostFlags=0;
    D6Status lastStatus=D6_OK;
    bool hasLastBatch=false,broken=false;
    // force and torque refer to the joint origin on side A, not the COM.
    bool feedbackValid=false;
    btVector3 forceA=btVector3(0,0,0),torqueA=btVector3(0,0,0);
    btVector3 forceB=btVector3(0,0,0),torqueB=btVector3(0,0,0);
    // Unmodified host impulse fields. Host SI and TGS angular conventions differ.
    btVector3 hostLinearImpulse=btVector3(0,0,0),hostAngularImpulse=btVector3(0,0,0);
    btVector3 force=btVector3(0,0,0),torque=btVector3(0,0,0);
};

// The owning handle is stable across parameter and backend changes.
// World access and mutation must be serialized on the host simulation thread.
class Joint {
    friend class World;
    friend struct LifecycleAccess;
    friend class Checkpoint;
    struct State;
    std::shared_ptr<State> state_;
    D6Status createImpl(const Session&,btDiscreteDynamicsWorld&,uint64_t,
                        ArticulationEndpoint,ArticulationEndpoint,
                        const Parameters&,Backend,bool referenced,int sweeps=-1);
public:
    Joint()=default;
    Joint(const Joint&)=delete;
    Joint& operator=(const Joint&)=delete;
    ~Joint();
    D6Status create(const Session&,btPhysXTgsDynamicsWorld&,uint64_t id,Endpoint a,Endpoint b,
                    const Parameters&,Backend);
    // Standard session. Rigid endpoints support both routes, links require TGS.
    D6Status createArticulation(const Session&,btPhysXArticulationDynamicsWorld&,uint64_t id,
                                ArticulationEndpoint a,ArticulationEndpoint b,
                                const Parameters&,Backend=Backend::TGS);
    // A real host D6 subtype for Gear/Rack references. Only the adapter owns it.
    D6Status cachePolicy(uint64_t,const D6COptionsV2&,D6PApiV2);
    D6Status readCache(D6CReportV2*,D6CSnapshotV2*) const;
    D6Status clearCacheHistory();
    D6Status phaseSample(D6TTraceV2&) const;
    D6Status rowPolicy(bool);
    D6Status rowSample(bool&) const;
    D6Status createPrepared(const Session&,World&,uint64_t,Endpoint,Endpoint,
                            const Parameters&,Backend,int sweeps);
    D6Status createReferenced(const Session&,World&,uint64_t id,Endpoint a,Endpoint b,
                              const Parameters&,Backend);
    btPhysXD6Constraint* coordinate() const noexcept;
    D6Status destroy() noexcept;
    // For application code that dropped a handle during a host callback.
    static D6Status collectRetired(btPhysXTgsDynamicsWorld&) noexcept;
    static D6Status collectRetired(btPhysXArticulationDynamicsWorld&,uint64_t id) noexcept;
    bool alive() const noexcept;
    D6Status parameters(Parameters&) const noexcept;
    D6Status update(const Parameters&);
    D6Status update(const Parameters&,Backend);
    D6Status setBackend(Backend);
    D6Status setBreakForce(btScalar force,btScalar torque);
    D6Status setEnabled(bool);
    D6Status repair();
    D6Status sleep();
    D6Status wake();
    // Preserve submitted joint-local placements, replace actors and COM offsets.
    D6Status rebind(Endpoint a,Endpoint b);
    // Requires d6::World for a committed-substep hook. Capacity 0 disables recording.
    D6Status setHistoryCapacity(unsigned n);
    D6Status history(std::vector<ImpulseSample>& out) const;
    D6Status info(JointInfo&) const noexcept;
    D6Status frame(unsigned,FrameSpace,D6Pose&) const noexcept;
    // Preview does not consume continuity history or change solve diagnostics.
    D6Status preview(D6InputV1&,D6BatchV1&) const noexcept;
    D6Status lastPrepared(D6InputV1&,D6BatchV1&) const noexcept;
    // Read-only diagnostic snapshot, before backend preprocessing and dt scaling.
    D6Status lastRows(btPhysXTgsJointRows&) const;
    D6Status lastPlan(D6PolicyPlanV1&) const;
    // lastImpulseSnapshot also works on typed interleaved PGS. Such a result
    // is observable but never seeds the next ordinary SI setup automatically.
    D6Status lastImpulseSnapshot(D6CacheV1&) const;
    D6Status lastImpulseCache(D6CacheV1&) const;
    D6Status cacheInfo(CacheInfo&) const;
    D6Status resetContinuity(const D6Quat* relativeSeed=nullptr);
    // For the V2 object binding in this build.
    D6Status actorFrame(unsigned,D6Pose&) const noexcept;
    void enableSourceMode();
    bool sourceMode() const noexcept;
    D6Status sourcePair(D6Quat*) const noexcept;
    D6Status setSourcePair(const D6Quat*);
};
}
}
