#pragma once

#include <d6x/original.h>
#include "btPhysXTwoPhase.h"
#include "btPhysXD6DriveConstraint.h"
#include "btBulletP2PPhaseConstraint.h"
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>

physxbridge::D6Drive mapDrive(const D6DescV1&);

// Keep the exact original object type (also required by the rollback guard).
// The worker owns world attachment, removal and endpoint lifetimes.
class Joint {
    using Drive = btPhysXD6DriveConstraint;
    using PhasePoint = btBulletP2PPhaseConstraint;
    using NativePoint = btPoint2PointConstraint;
    std::unique_ptr<btTypedConstraint> joint_;

    static_assert(sizeof(btScalar)==4 && physxbridge::D6DriveRows::Capacity==D6PREP_MAX_ROWS,
                  "Original D6 requires FP32 and the pinned row capacity");

    static D6Vec3 vec(const btVector3& v) { return {v.x(),v.y(),v.z()}; }
    static D6Vec3 vec(const physx::PxVec3& v) { return {v.x,v.y,v.z}; }
    static btVector3 point(D6Vec3 v) { return btVector3(v.x,v.y,v.z); }
    static D6Quat quat(const physx::PxQuat& q) { return {q.x,q.y,q.z,q.w}; }
    static physx::PxQuat rotation(D6Quat q) { return physx::PxQuat(q.x,q.y,q.z,q.w); }
    static bool nonnegative(float x) { return std::isfinite(x) && x>=0; }

    static void validate(const D6OJoint& j) {
        if(j.reserved || j.disable_collision>1 || !j.id || j.bodies[0]==j.bodies[1])
            throw std::invalid_argument("Invalid joint identity, endpoint or collision flag");
        if(j.kind==D6O_D6) {
            if((j.options & ~uint32_t(D6O_SNAPSHOT|D6O_FEEDBACK|D6O_CACHE)) ||
               !nonnegative(j.break_force) || !nonnegative(j.break_torque))
                throw std::invalid_argument("Invalid D6 options or break thresholds");
            return;
        }
        if(j.kind!=D6O_P2P && j.kind!=D6O_NATIVE_P2P)
            throw std::invalid_argument("Unknown joint kind");
        if((j.options & ~uint32_t(D6O_SNAPSHOT)) || (j.kind==D6O_NATIVE_P2P && j.options) ||
           j.use_world_erp>1 || !nonnegative(j.erp) || j.erp>1 ||
           !nonnegative(j.damping) || j.damping>1 || !nonnegative(j.clamp))
            throw std::invalid_argument("Invalid P2P options, ERP, damping or clamp");
        for(auto v : j.pivot)
            if(!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
                throw std::invalid_argument("Invalid P2P pivot");
    }
    static PhasePoint::Parameters params(const D6OJoint& j) {
        PhasePoint::Parameters p;
        p.pivotA=point(j.pivot[0]);
        p.pivotB=point(j.pivot[1]);
        p.useWorldErp=bool(j.use_world_erp);
        p.erp=j.erp;
        p.damping=j.damping;
        p.impulseClamp=j.clamp;
        return p;
    }
    static void nativeParams(NativePoint& p,const D6OJoint& j) {
        if(j.use_world_erp && (p.getFlags() & BT_P2P_FLAGS_ERP))
            throw std::invalid_argument("Native P2P cannot clear its explicit ERP. Recreate this joint");
        p.setPivotA(point(j.pivot[0]));
        p.setPivotB(point(j.pivot[1]));
        p.m_setting.m_damping=j.damping;
        p.m_setting.m_impulseClamp=j.clamp;
        if(!j.use_world_erp) p.setParam(BT_CONSTRAINT_ERP,j.erp);
    }
    static void options(Drive& d,const D6OJoint& j) {
        // Each source setter checks for a change before invalidating history.
        d.setImpulseCacheEnabled(bool(j.options&D6O_CACHE));
        d.setImpulseSnapshotEnabled(bool(j.options&D6O_SNAPSHOT));
        d.setForceFeedbackEnabled(bool(j.options&D6O_FEEDBACK));
        d.setBreakForce(j.break_force,j.break_torque);
    }
    static D6RowV1 row(const physxbridge::D6DriveRows& set,int i) {
        const auto& r=set.rows[i];
        D6RowV1 v{};
        v.linear0=vec(r.linear0);
        v.linear1=vec(r.linear1);
        v.angular0=vec(r.angular0);
        v.angular1=vec(r.angular1);
        v.geometric_error=r.geometricError;
        v.velocity_target=r.velocityTarget;
        v.min_impulse=r.minImpulse;
        v.max_impulse=r.maxImpulse;
        float mods[2];
        static_assert(sizeof(mods)==sizeof(r.mods),"Unexpected PhysX row layout");
        std::memcpy(mods,&r.mods,sizeof(mods));
        v.mod0=mods[0];
        v.mod1=mods[1];
        v.flags=r.flags;
        v.solve_hint=r.solveHint;
        v.axis=set.ids[i].axis;
        v.kind=uint32_t(set.ids[i].kind);
        return v;
    }
    static void rows(const Drive& d,D6OResult& out) {
        const auto& source=d.getSourceRows();
        const auto& prepared=d.getPreparedRows();
        const auto& transform=d.getRowTransform();
        const auto& selection=d.getRowSelection();
        if(uint32_t(source.count)>D6PREP_MAX_ROWS || uint32_t(prepared.count)>D6PREP_MAX_ROWS)
            throw std::runtime_error("Original D6 row capacity exceeded");
        out.source_count=uint32_t(source.count);
        out.locked=source.locked;out.limited=source.limited;out.driving=source.driving;
        out.count=uint32_t(prepared.count);
        out.omitted=selection.omittedMask;
        for(int i=0;i<source.count;++i) out.source[i]=row(source,i);
        for(int i=0;i<prepared.count;++i) {
            out.prepared[i]=row(prepared,i);
            out.origin[i]=transform.sourceIndex[i];
            out.index[i]=selection.originalIndex[i];
            for(int k=0;k<source.count;++k) out.weights[i][k]=transform.weights[i][k];
            const auto& v=d.diagnostics[i];
            out.diag[i]={v.response,v.initialSpeed,v.positionRhs,v.velocityRhs,
                         v.inverseDiagonal,v.cfm,v.lower,v.upper,v.positionImpulse,v.velocityImpulse};
        }
        out.rows_valid=1;
    }
    static void feedback(const Drive::ForceFeedbackSnapshot& f,D6OFeedback& out) {
        out.force=vec(f.value.force);
        out.torque=vec(f.value.torque);
        out.offset=vec(f.body0WorldOffset);
        out.dt=f.dt;
        out.rows=uint32_t(f.rowCount);
        out.substep=f.substep;
    }
    static void history(const Drive& d,D6OResult& out) {
        physxbridge::D6ImpulseSnapshot s;
        if(d.tryGetImpulseSnapshot(s)) {
            if(uint32_t(s.sourceCount)>D6PREP_MAX_ROWS)
                throw std::runtime_error("Original D6 snapshot capacity exceeded");
            out.snapshot_valid=1;
            out.snapshot_dt=s.dt;
            out.snapshot_substep=s.substep;
            out.snapshot_revision=s.parameterRevision;
            for(int i=0;i<s.sourceCount;++i) {
                out.source_position[i]=s.entries[i].positionImpulse;
                out.source_velocity[i]=s.entries[i].velocityImpulse;
            }
        }
        Drive::ImpulseCacheReport report;
        if(!d.tryGetImpulseCacheReport(report)) return;
        out.cache_valid=1;
        out.cache_substep=report.substep;
        out.had_history=report.hadHistory;
        out.position_seed_rows=report.positionSeedRows;
        out.velocity_seed_rows=report.velocitySeedRows;
        out.admission=int32_t(report.admission);
        out.capture=int32_t(report.capture);
        if(report.admission!=physxbridge::D6ReuseStatus::Ready) return;
        const auto& v=report.candidate;
        if(uint32_t(v.count)>D6PREP_MAX_ROWS)
            throw std::runtime_error("Original D6 candidate capacity exceeded");
        auto& candidate=out.candidate;
        candidate.version=D6PREP_ABI_V1;
        candidate.size=sizeof(candidate);
        candidate.count=uint32_t(v.count);
        candidate.position_clamped=v.positionClamped;
        candidate.velocity_clamped=v.velocityClamped;
        candidate.basis_inverted=v.basisInverted;
        candidate.prepared_rows_reused=v.preparedRowsReused;
        candidate.prepared_basis_changed=v.preparedBasisChanged;
        candidate.moving_basis_predicted=v.movingBasisPredicted;
        candidate.basis_condition=v.basisCondition;
        candidate.prepared_basis_condition=v.preparedBasisCondition;
        candidate.substep=v.substep;
        for(int i=0;i<v.count;++i) {
            candidate.position[i]=v.position[i];
            candidate.velocity[i]=v.velocity[i];
        }
    }
    static void readPoint(const PhasePoint& p,D6OResult& out,bool fresh) {
        if(fresh && p.isEnabled() && p.getDiagnostics(0).response>0) {
            out.rows_valid=1;
            out.count=3;
            for(int i=0;i<3;++i) {
                // The original P2P exposes just these six fields.
                const auto& r=p.getDiagnostics(i);
                auto& dst=out.diag[i];
                dst.response=r.response;
                dst.initial_speed=r.initialSpeed;
                dst.position_rhs=r.positionRhs;
                dst.velocity_rhs=r.velocityRhs;
                dst.position_impulse=r.positionImpulse;
                dst.velocity_impulse=r.velocityImpulse;
            }
        }
        PhasePoint::ResultSnapshot s;
        if(!p.tryGetResultSnapshot(s)) return;
        out.p2p_valid=1;
        auto& dst=out.p2p;
        dst.dt=s.dt;
        dst.substep=s.substep;
        dst.position_impulse=vec(s.positionImpulse);
        dst.velocity_impulse=vec(s.velocityImpulse);
        dst.offset[0]=vec(s.offsetA); dst.offset[1]=vec(s.offsetB);
        dst.linear[0]=vec(s.linearImpulseA); dst.linear[1]=vec(s.linearImpulseB);
        dst.angular[0]=vec(s.angularImpulseA); dst.angular[1]=vec(s.angularImpulseB);
        dst.force[0]=vec(s.forceA); dst.force[1]=vec(s.forceB);
        dst.torque[0]=vec(s.torqueA); dst.torque[1]=vec(s.torqueB);
    }
public:
    D6OJoint config;
    Joint(physxbridge::TwoPhaseContext& ctx,btRigidBody& a,btRigidBody& b,const D6OJoint& j)
        : config(j) {
        validate(j);
        if(j.kind==D6O_D6) {
            auto d=std::make_unique<Drive>(ctx,a,b,mapDrive(j.desc));
            options(*d,j);
            joint_=std::move(d);
        } else if(j.kind==D6O_P2P) {
            auto p=std::make_unique<PhasePoint>(ctx,a,b,params(j));
            p->setResultSnapshotEnabled(bool(j.options&D6O_SNAPSHOT));
            joint_=std::move(p);
        } else {
            auto p=std::make_unique<NativePoint>(a,b,point(j.pivot[0]),point(j.pivot[1]));
            nativeParams(*p,j);
            joint_=std::move(p);
        }
    }
    btTypedConstraint& raw() { return *joint_; }
    void update(const D6OJoint& j) {
        validate(j);
        if(j.kind!=config.kind || j.id!=config.id || j.bodies[0]!=config.bodies[0] ||
           j.bodies[1]!=config.bodies[1] || j.disable_collision!=config.disable_collision)
            throw std::invalid_argument("Cannot change joint identity or topology in update");
        if(j.kind==D6O_D6) {
            auto& d=static_cast<Drive&>(raw());
            if(std::memcmp(&j.desc,&config.desc,sizeof(j.desc))!=0) d.setParameters(mapDrive(j.desc));
            if(j.options!=config.options || j.break_force!=config.break_force || j.break_torque!=config.break_torque)
                options(d,j);
        } else {
            const bool changed=std::memcmp(j.pivot,config.pivot,sizeof(j.pivot))!=0 ||
                j.use_world_erp!=config.use_world_erp || j.erp!=config.erp ||
                j.damping!=config.damping || j.clamp!=config.clamp;
            if(j.kind==D6O_P2P) {
                auto& p=static_cast<PhasePoint&>(raw());
                if(changed) p.setParameters(params(j));
                if(j.options!=config.options) p.setResultSnapshotEnabled(bool(j.options&D6O_SNAPSHOT));
            } else if(changed) {
                nativeParams(static_cast<NativePoint&>(raw()),j);
            }
        }
        config=j;
    }
    void control(uint32_t action,const D6Quat* seed) {
        if(action==D6O_ENABLE || action==D6O_DISABLE) {
            const bool enabled=action==D6O_ENABLE;
            // The native setter is nonvirtual and would bypass breakage checks.
            if(config.kind==D6O_D6) static_cast<Drive&>(raw()).setEnabled(enabled);
            else if(config.kind==D6O_P2P) static_cast<PhasePoint&>(raw()).setEnabled(enabled);
            else raw().setEnabled(enabled);
            return;
        }
        if(config.kind!=D6O_D6) throw std::invalid_argument("D6 joint required");
        auto& d=static_cast<Drive&>(raw());
        switch(action) {
            case D6O_RESET_BREAK: d.resetBreakage(); break;
            case D6O_CLEAR_QUAT: d.clearQuaternionState(); break;
            case D6O_SET_QUAT:
                if(!seed) throw std::invalid_argument("Expected two quaternion seeds");
                d.setQuaternionState({rotation(seed[0]),rotation(seed[1])});
                break;
            default: throw std::invalid_argument("Invalid joint control");
        }
    }
    void read(D6OResult& out,bool fresh) {
        out.kind=config.kind;
        out.enabled=raw().isEnabled();
        if(config.kind==D6O_NATIVE_P2P) return;
        if(config.kind==D6O_P2P) {
            readPoint(static_cast<PhasePoint&>(raw()),out,fresh);
            return;
        }
        const auto& d=static_cast<const Drive&>(raw());
        out.revision=d.getParameterRevision();
        out.broken=d.isBroken();
        if(d.hasQuaternionState()) {
            const auto seed=d.getQuaternionState();
            out.quaternion[0]=quat(seed.body0);
            out.quaternion[1]=quat(seed.body1);
            out.quaternion_valid=1;
        }
        Drive::BreakEvent event;
        if(d.tryGetBreakEvent(event)) {
            out.event_valid=1;
            feedback(event.feedback,out.event);
            out.force_threshold=event.forceThreshold;
            out.torque_threshold=event.torqueThreshold;
            out.force_exceeded=event.forceExceeded;
            out.torque_exceeded=event.torqueExceeded;
        }
        Drive::ForceFeedbackSnapshot force;
        if(d.tryGetForceFeedback(force)) {
            out.feedback_valid=1;
            feedback(force,out.feedback);
        }
        history(d,out);
        if(fresh && out.enabled && !out.broken) rows(d,out);
    }
};
