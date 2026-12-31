#include <vector>
#include <d6z/host.h>
#include <d6j/host.h>
#include <d6w/host.h>
#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>
#include "orientation.h"
#pragma once
#include "detail.hpp"
#include "d6adapter/world.hpp"
#include <BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h>
#include <BulletDynamics/Dynamics/btPhysXTgsBody.h>
#include <BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h>
#include <cstring>
#include <cfenv>
#if defined(__SSE__)
#include <xmmintrin.h>
#endif
#include <utility>

extern "C" void d6rhsGetRotation(const double*,float*);
namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif

namespace detail {
// Ignore sticky status flags. Changed rounding, FTZ or DAZ invalidates
// the source snapshot, even if the input bits have not changed.
inline unsigned fpMode() {
#if defined(__SSE__)
    return unsigned(_mm_getcsr())&0xffc0u;
#else
    return unsigned(std::fegetround());
#endif
}
inline D6Pose product(const D6Pose& a,const D6Pose& b) {
    const auto q=quat(a.q);
    return {pack(vec(a.p)+quatRotate(q,vec(b.p))),pack((q*quat(b.q)).normalized())};
}
inline D6Pose relative(const D6Pose& parent,const D6Pose& world) {
    const auto q=quat(parent.q).inverse();
    return {pack(quatRotate(q,vec(world.p)-vec(parent.p))),pack((q*quat(world.q)).normalized())};
}
inline D6Pose com(const Endpoint& end) {
    // Static bodies can be far from the origin. The generic callback supplies
    // identity for them and btTransform alone cannot represent quaternion sign.
    if (!end.body) return identityPose();
    return {pack(end.body->getCenterOfMassPosition()),pack(end.body->getCenterOfMassRotation())};
}
inline bool same(D6Quat a,D6Quat b) { return a.x==b.x && a.y==b.y && a.z==b.z && a.w==b.w; }
inline bool identity(const D6Pose& x) {
    return x.p.x==0 && x.p.y==0 && x.p.z==0 && same(x.q,identityPose().q);
}
inline bool member(btDiscreteDynamicsWorld& world,const btRigidBody& body) {
    const int i=body.getWorldArrayIndex();
    return i>=0 && i<world.getNumCollisionObjects() && world.getCollisionObjectArray()[i]==&body;
}
inline btConstraintSolverBackend host(Backend b) {
    return b==Backend::TGS ? BT_CONSTRAINT_BACKEND_PHYSX_TGS : BT_CONSTRAINT_BACKEND_BULLET;
}
constexpr unsigned ownedFlags=BT_PX_DISABLE_PREPROCESSING|BT_PX_DRIVE_LIMITS_ARE_FORCES|BT_PX_ENABLE_EXTENDED_LIMITS;
}
using detail::pack;
using detail::quat;
using detail::vec;
using detail::com;
using detail::product;
using detail::relative;
using detail::identity;
using detail::same;
using detail::host;
using detail::ownedFlags;

struct Joint::State final : btPhysXConstraintConnector {
    btPhysXTgsDynamicsWorld* world;
    btPhysXArticulationDynamicsWorld* multi;
    btPhysXArticulation* trees[2]={nullptr,nullptr};
    bool linked() const { return trees[0] || trees[1]; }
    btPhysXConstraintLifecycle& life() const {
        return multi ? multi->getConstraintLifecycle() : world->getConstraintLifecycle();
    }
    btDiscreteDynamicsWorld& scene() const {
        if (multi) return *multi;
        return *world;
    }
    bool worldOK() const {
        return multi ? multi->getArticulationStatus().isOk() : world->getTgsStatus().isOk();
    }
    bool routeTo(Backend route) {
        const auto value=host(route);
        return multi ? multi->setConstraintBackend(owner(),value).isOk()
                     : world->setConstraintBackend(owner(),value).isOk();
    }
    bool trackedTree=false;
    World* manager=nullptr;
    btPhysXCustomConstraint* native=nullptr;
    struct Reference;
    std::unique_ptr<btPhysXD6Constraint> typed;
    bool savedCoverValid=false,latched=false;
    btQuaternion savedCover=btQuaternion::getIdentity();
    D6Status attachReference(Backend);
    D6Status latchReference();
    bool setReferenceFrames(const Parameters&);
    btPhysXOrdinaryRigidJoint* owner() const {
        if (native) return native;
        return typed.get();
    }
    bool ready() const { return (world || multi) && owner(); }
    bool attached() const {
        return &owner()->getRigidBodyA()==(ends[0].body?ends[0].body:&btTypedConstraint::getFixedBody()) &&
               &owner()->getRigidBodyB()==(ends[1].body?ends[1].body:&btTypedConstraint::getFixedBody());
    }
    bool masked=false,repairRefs=false;
    unsigned limit=0;
    size_t head=0;
    std::vector<ImpulseSample> samples;
    void record(btScalar dt);
    void ordered(std::vector<ImpulseSample>& out) const;
    bool sleeping() const;
    void wakeActors();
    void invalidate();
    struct Advanced {
        D6PolicyPlanV1 plan={};
        D6CacheV1 cache={};
        D6ReuseContextV1 context={};
        D6CandidateV1 candidate={};
        CacheInfo info;
        btTransform after[2];
        float totals[D6PREP_MAX_ROWS]={};
        unsigned mask=0;
        bool valid=false,ordinarySI=false,reusable=false;
    };
    std::unique_ptr<Advanced> advanced;
    struct Cache {
        // Allocate only for joints opted into high-precision cache tracking.
        std::unique_ptr<D6WTraceV2[]> ordered;
        btTwo::LayoutRef tgsLayout;
        std::vector<uintptr_t> nativePeers;
        D6COptionsV2 options{};
        D6PApiV2 projection{};
        D6CReportV2 report{};
        D6PResultV2 snapshot{};
        uint64_t token=0,epoch=1,substep=0;
        D6ReuseResult reason=D6_REUSE_NO_HISTORY;
        uint32_t visited=0,signature=0,fpMode=0;
        int solverMode=0;
        btScalar lastDt=0;
        btVector3 mass[2],inertia[2];
        bool published=false,sampled=false,exhausted=false;
    };
    std::unique_ptr<Cache> common;
    void dropCache(D6ReuseResult reason);
    static bool supplyCache(void*,int,btScalar&);
    void finishCache(bool,btScalar);
    void beginCache(btPrepared1D& first);
    std::unique_ptr<D6TTraceV2> phase;
    std::unique_ptr<D6HTraceV2> phasePrecision, sparePrecision;
    std::unique_ptr<D6VBodyV2[]> poses;
    bool continuous=false;
    mutable std::unique_ptr<D6ZInfoV2> spatial;
    bool relativeBuild() const {
        auto* p=btTwo::get(world);
        return p && p->spatial==D6Z_RELATIVE64 && jPolicy && sweeps>=0;
    }
    // An inactive trace is never visible to readers. Broken traces stay live
    // until the normal lifecycle invalidates them.
    std::unique_ptr<D6TTraceV2> spareTrace;
    void retirePhase(){continuous=false;if(phasePrecision)sparePrecision=std::move(phasePrecision);if(phase)spareTrace=std::move(phase);}
    void openPhase(){
        if(!phase)phase=std::move(spareTrace);
        if(phase)*phase=D6TTraceV2{};
        else phase.reset(new D6TTraceV2{});
    }
    unsigned jPolicy=0,jCalls=0;
    std::vector<D6JSampleV2> jTrace;
    bool response64=false;
    int sweeps=-1;
    bool rowStored=false,rowSample=false;
    bool willReference=false;
    btScalar duration=0;
    unsigned flags(const D6DescV1& d) const {
        return shaderFlags(d)|(advanced?unsigned(BT_PX_DISABLE_PREPROCESSING):0u);
    }
    D6Status build(const D6InputV1&,btPhysX1DConstraint*,unsigned,btPhysXConstraintInvMassScale&,
                   btVector3&,btVector3&,btVector3&,D6BatchV1&,Backend,bool,unsigned&) const;
    void commitCache(bool,btScalar);
    void checkpoint(btScalar dt) {
        if(!phase || !phase->broken || !owner()->isBroken())retirePhase();
        jCalls=0;
        rowSample=false;
        if(common){
            common->visited=0;common->sampled=common->published=false;
            if(common->substep==UINT64_MAX)common->exhausted=true;
            else ++common->substep;
        }
        duration=dt;
        if (advanced) {
            advanced->mask=0;
            advanced->ordinarySI=false;
            advanced->info=CacheInfo();
        }
        masked=owner()->isEnabled() && !(trackedTree && linked()) && sleeping();
        if (masked) owner()->setEnabled(false);
        savedCover=cover;
        savedCoverValid=hasCover;
        // A skipped or not-yet-visited joint cannot supply this step's data
        // or explain this step's failure.
        diag.lastStatus=D6_OK;
        diag.hasLastBatch=false;
    }
    void finish(bool ok,btScalar dt) {
        if (masked) { owner()->setEnabled(true); masked=false; }
        latched=false;
        duration=0;
        if((!ok || !diag.hasLastBatch) && !(phase && phase->broken && owner()->isBroken()))retirePhase();
        if (advanced) commitCache(ok,dt);
        rowSample=ok && sweeps>=0 && diag.hasLastBatch && !retired && preparedRoute==Backend::PGS;
        if (ok) {
            if (diag.hasLastBatch && !retired) {
                if (sourceSetter && config.desc.extended_limits) {
                    pair[0]=latest.body[0].q;pair[1]=latest.body[1].q;
                }
                record(dt);
            }
            return;
        }
        hasCover=savedCoverValid;
        cover=savedCover;
        diag.hasLastBatch=false;
        if (diag.lastStatus==D6_OK) diag.lastStatus=D6_HOST_REJECTED;
    }
    Endpoint ends[2];
    Parameters config;
    Session session;
    // Only one persistent input/batch pair. It serves as the diagnostic
    // snapshot and, for an explicitly pure provider, an exact-match memo.
    struct Candidate { D6InputV1 input; D6BatchV1 raw; };
    bool repeatable=false,rawValid=false;
    unsigned rawMode=0,frameMode=0;
    D6Pose frames[2];
    bool framesValid=false;
    Backend preparedRoute=Backend::PGS;
    bool hit(const D6InputV1& x) const {
        return rawValid && !std::memcmp(x.body,latest.body,sizeof(x.body)) &&
               !std::memcmp(&x.desc,&latest.desc,sizeof(x.desc)) && rawMode==detail::fpMode();
    }
    State* token=this;
    std::shared_ptr<State> retired;
    JointInfo diag;
    D6InputV1 latest={};
    D6BatchV1 batch={};
    bool sourceSetter=false,pairValid=false;
    D6Quat pair[2]={};
    D6Quat sourceOrientation(int i) const {
        const auto* b=ends[i].body;
        if(b){
            auto* call=btTwo::get(world);
            if(call && (call->spatial==D6Z_RHS32 || call->spatial==D6Z_ISLAND32) && jPolicy==D6J_SOURCE32){
                // Read the original FP32 transform rotation before the common
                // source setter performs unit validation and sign continuity.
                double m[12];float r[4];
                btTwo::copyPose(m,b->getCenterOfMassTransform());
                d6rhsGetRotation(m+3,r);
                return {r[0],r[1],r[2],r[3]};
            }
        }
        return b ? pack(b->getCenterOfMassTransform().getRotation()) : identityPose().q;
    }
    bool hasCover=false;
    btQuaternion cover=btQuaternion::getIdentity();

    State(const Session& s,btPhysXTgsDynamicsWorld* w,btPhysXArticulationDynamicsWorld* art,
          uint64_t id,Endpoint a,Endpoint b)
        :world(w),multi(art),ends{a,b},session(s),repeatable(s.repeatableRows()) {
            diag.id=id;
            if (s.policy()) advanced.reset(new Advanced);
        }

    Backend backend() const {
        if (multi) {
            // The host keeps Bullet constraints and extended/ordinary TGS
            // constraints in disjoint arrays. Links are always extended.
            if (!linked())
                for (int i=0;i<multi->getNumConstraints();++i)
                    if (multi->getConstraint(i)==owner()) return Backend::PGS;
            return Backend::TGS;
        }
        return world->getConstraintBackend(owner())==BT_CONSTRAINT_BACKEND_PHYSX_TGS?Backend::TGS:Backend::PGS;
    }
    void changed(bool reset,const Candidate* stage=nullptr) {
        invalidate();
        rawValid=false;
        framesValid=false;
        // Promote only after successful registration / update. A failed
        // candidate must leave both the old cache and diagnostics intact.
        if (stage && repeatable) {
            latest=stage->input;
            batch=stage->raw;
            rawValid=true;
            rawMode=frameMode=detail::fpMode();
            frames[0]=latest.desc.frame[0]; frames[1]=latest.desc.frame[1];
            framesValid=true;
        }
        if (reset) hasCover=false;
        ++diag.revision;
        diag.hasLastBatch=false;
        diag.lastStatus=D6_OK;
    }
    void connectToConstraint(btPhysXCustomConstraint& c) override { native=&c; }
    const void* prepareData(unsigned& bytes) override { bytes=sizeof(token); return &token; }
    void onConstraintRelease() override {
        auto pin=std::move(retired);
        if (manager) manager->forget(this);
        manager=nullptr;
        native=nullptr;
        world=nullptr;
        multi=nullptr;
        trees[0]=trees[1]=nullptr;
        session.reset();
    }
    void onComShift(unsigned i) override {
        if (i>1 || !ends[i].body) return;
        D6Pose next=pose(owner()->getActorToCom(int(i)));
        if (quat(ends[i].actorInCom.q).dot(quat(next.q))<0) next.q=pack(-quat(next.q));
        ends[i].actorInCom=next;
        changed(false);
    }
    void onOriginShift(const btVector3& shift) override {
        for (unsigned i=0;i<2;++i) if (!ends[i].body) {
            auto& p=config.desc.frame[i].p;
            p=pack(vec(p)-shift);
        }
        changed(false);
    }

    D6Pose local(const Parameters& p,unsigned i) const {
        return p.space[i]==FrameSpace::Actor && !identity(ends[i].actorInCom)
            ? product(ends[i].actorInCom,p.desc.frame[i]) : p.desc.frame[i];
    }
    // World inputs on actors are placements, converted once at submission.
    // COM-relative inputs stay fixed to the COM through a COM notification.
    D6Status stage(Parameters& p,Backend next,bool& reset,Candidate& staged) const {
        if (next>Backend::TGS) return D6_INVALID;
        if (linked() && next!=Backend::TGS) return D6_UNSUPPORTED;
        const auto rc=detail::header(p);
        if (rc!=D6_OK) return rc;
        reset=config.desc.extended_limits!=p.desc.extended_limits;
        for (unsigned i=0;i<2;++i) {
            const auto& end=ends[i];
            if (!end.body) {
                if (!identity(end.actorInCom)) return D6_INVALID;
                p.space[i]=FrameSpace::World;
            } else {
                if (!detail::valid(end.actorInCom)) return D6_INVALID;
                if (next==Backend::TGS && (!btPhysXTgsIsAxisMask(end.body->getLinearFactor()) ||
                    !btPhysXTgsIsAxisMask(end.body->getAngularFactor()))) return D6_UNSUPPORTED;
                if (p.space[i]==FrameSpace::World) {
                    const auto body=com(end);
                    if (!detail::valid(body)) return D6_INVALID;
                    p.desc.frame[i]=relative(product(body,end.actorInCom),p.desc.frame[i]);
                    p.space[i]=FrameSpace::Actor;
                }
            }
            if (config.space[i]!=p.space[i] || !same(config.desc.frame[i].q,p.desc.frame[i].q)) reset=true;
        }
        return inspect(p,!reset,staged.input,staged.raw,next);
    }
    D6Status inputFor(const Parameters& p,bool history,D6InputV1& x,btQuaternion& q) const {
        x.version=D6PREP_ABI_V1; x.size=sizeof(x); x.desc=p.desc;
        const bool committed=&p==&config;
        const bool fixed=committed && framesValid && frameMode==detail::fpMode();
        for (unsigned i=0;i<2;++i) {
            x.body[i]=com(ends[i]);
            if (!detail::valid(x.body[i])) return D6_INVALID;
            if (!committed && (!detail::valid(ends[i].actorInCom) || !detail::valid(p.desc.frame[i])))
                return D6_INVALID;
            x.desc.frame[i]=fixed?frames[i]:local(p,i);
            if (!fixed && !detail::valid(x.desc.frame[i])) return D6_INVALID;
        }
        if(sourceSetter) {
            const bool signedPose=committed && p.desc.extended_limits;
            if(signedPose && !pairValid)return D6_SOURCE_REJECTED;
            for(int k=0;k<2;++k){
                x.body[k].q=sourceOrientation(k);
                if(!d6b::body(x.body[k].q,signedPose?&pair[k]:nullptr))return D6_SOURCE_REJECTED;
            }
            q=btQuaternion::getIdentity();
            return D6_OK;
        }
        if (p.desc.extended_limits) {
            const auto a=quat(x.body[0].q)*quat(x.desc.frame[0].q);
            const auto b=quat(x.body[1].q)*quat(x.desc.frame[1].q);
            q=(a.inverse()*b).normalized();
            if (history && hasCover && cover.dot(q)<0) {
                x.body[1].q=pack(-quat(x.body[1].q));
                q=-q;
            }
        }
        return D6_OK;
    }
    D6Status inspect(const Parameters& p,bool history,D6InputV1& input,D6BatchV1& output,Backend route) const {
        D6InputV1 x;
        btQuaternion q;
        const auto rc=inputFor(p,history,x,q);
        if (rc!=D6_OK) return rc;
        if (!advanced && hit(x)) {
            input=x;
            output=batch;
            return D6_OK;
        }
        btPhysX1DConstraint rows[D6PREP_MAX_ROWS];
        btPhysXConstraintInvMassScale mass;
        btVector3 offset,a,b;
        unsigned n=0;
        const auto status=build(x,rows,D6PREP_MAX_ROWS,mass,offset,a,b,output,route,false,n);
        if (status==D6_OK) input=x;
        return status;
    }
    static unsigned prepare(btPhysX1DConstraint* rows,btVector3& offset,unsigned cap,
        btPhysXConstraintInvMassScale& mass,const void* data,const btTransform&,const btTransform&,
        bool extended,btVector3& anchorA,btVector3& anchorB) {
        if (!data) return cap+1;
        State* self=nullptr;
        std::memcpy(&self,data,sizeof(self));
        if (!self) return cap+1;
        if (self->retired) {
            offset.setZero(); anchorA.setZero(); anchorB.setZero();
            return 0;
        }
        return self->emit(rows,offset,cap,mass,extended,anchorA,anchorB);
    }

    // The callback and the real D6 subtype both pass through this single
    // validation and preparation point. Only the simulation consumes history.
    unsigned emit(btPhysX1DConstraint* rows,btVector3& offset,unsigned cap,
                  btPhysXConstraintInvMassScale& mass,bool extended,btVector3& a,btVector3& b) {
        ++diag.prepareCalls;
        diag.hasLastBatch=false;
        D6InputV1 x;
        btQuaternion q;
        auto& status=diag.lastStatus;
        status=attached() && extended==bool(config.desc.extended_limits) &&
               (!native || (native->getFlags()&ownedFlags)==flags(config.desc))
            ? inputFor(config,true,x,q) : D6_HOST_REJECTED;
        unsigned n=0;
        if (status==D6_OK) {
            // Basic raw translation has no backend-specific policy. Avoid
            // the host's linear route scan except when policy needs it.
            if (advanced) preparedRoute=backend();
            status=build(x,rows,cap,mass,offset,a,b,batch,preparedRoute,true,n);
        }
        if (status!=D6_OK) { rawValid=false; return cap+1; }
        latest=x;
        rawValid=repeatable && !relativeBuild();
        rawMode=detail::fpMode();
        if (!framesValid || frameMode!=rawMode) {
            frames[0]=x.desc.frame[0]; frames[1]=x.desc.frame[1];
            frameMode=rawMode;
            framesValid=true;
        }
        diag.hasLastBatch=true;
        if (extended && !sourceSetter) { cover=q; hasCover=true; }
        return n;
    }
};
}
}
