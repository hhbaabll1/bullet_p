#include <stdexcept>
#include "force.hpp"
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <d6r/detail.hpp>
#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>
#include "state.hpp"
#include "rhs.hpp"
#include "effective.hpp"
#include "ordered.hpp"
#include <BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h>
#include <algorithm>
#include <BulletDynamics/ConstraintSolver/btSolverConstraint.h>
#include <BulletDynamics/ConstraintSolver/btSolverBody.h>
#include "island.hpp"

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif

namespace {
btRigidBody& body(const Endpoint& end) {
    return end.body?*end.body:btTypedConstraint::getFixedBody();
}
btTransform transform(D6Pose p) { return btTransform(quat(p.q),vec(p.p)); }

D6Status addRouted(btPhysXTgsDynamicsWorld& w,btTypedConstraint& joint,
                   bool disableCollision,btConstraintSolverBackend backend) {
    if (w.getConstraintLifecycle().busy()) return D6_BUSY;
    // The pinned host has two disjoint type ranges. Managed custom joints
    // belong to the host lifecycle and never enter the caller-owned path.
    const auto kind=joint.getConstraintType();
    const bool native=kind>=POINT2POINT_CONSTRAINT_TYPE && kind<=D6_SPRING_2_CONSTRAINT_TYPE;
    const bool migrated=kind>=DISTANCE_CONSTRAINT_TYPE && kind<=PHYSX_RACK_AND_PINION_CONSTRAINT_TYPE;
    if (backend==BT_CONSTRAINT_BACKEND_BULLET ? !native : !migrated) return D6_UNSUPPORTED;
    for (int i=0;i<w.getNumConstraints();++i)
        if (w.getConstraint(i)==&joint) return D6_BUSY;
    const auto& a=joint.getRigidBodyA();
    const auto& b=joint.getRigidBodyB();
    if (&a==&b) return D6_INVALID;
    for (const auto* body:{&a,&b})
        if (body!=&btTypedConstraint::getFixedBody() && !detail::member(w,*body)) return D6_INVALID;

    // The host only accepts a per-joint selection after registration.
    const int before=w.getNumConstraints();
    w.addConstraint(&joint,disableCollision);
    if (w.getNumConstraints()!=before+1) return D6_HOST_REJECTED;
    if (!w.setConstraintBackend(&joint,backend).isOk() ||
        w.getConstraintBackend(&joint)!=backend) {
        w.removeConstraint(&joint);
        return D6_HOST_REJECTED;
    }
    return D6_OK;
}

}

D6Status addBulletPGS(btPhysXTgsDynamicsWorld& w,btTypedConstraint& joint,bool disableCollision) {
    return addRouted(w,joint,disableCollision,BT_CONSTRAINT_BACKEND_BULLET);
}

D6Status addPhysXTGS(btPhysXTgsDynamicsWorld& w,btTypedConstraint& joint,bool disableCollision) {
    return addRouted(w,joint,disableCollision,BT_CONSTRAINT_BACKEND_PHYSX_TGS);
}

// A true host D6 is required: Gear and Rack dispatch by type then read
// nonvirtual D6 coordinates from the base frames. All rows are external.
struct Joint::State::Reference final : btPhysXD6Constraint, btBackendPreparation, btProgramSource, btPreparedSeedSource {
    State& s;
    explicit Reference(State& state)
        :btPhysXD6Constraint(body(state.ends[0]),body(state.ends[1]),
                             btTransform::getIdentity(),btTransform::getIdentity()),s(state) {}

    bool configure(const Parameters& p) {
        btConstraintLocalFrame frames[2];
        for (int i=0;i<2;++i) {
            auto& f=frames[i];
            f.m_space=p.space[i]==FrameSpace::World?BT_CONSTRAINT_WORLD_FRAME:
                      p.space[i]==FrameSpace::Actor?BT_CONSTRAINT_ACTOR_FRAME:BT_CONSTRAINT_COM_FRAME;
            f.m_transform=transform(p.desc.frame[i]);
            if (!validFrame(f)) return false;
        }
        return setFrames(frames[0],frames[1]).isOk();
    }
    void onPhysXOriginShift(const btVector3& shift) override {
        btPhysXOrdinaryRigidJoint::onPhysXOriginShift(shift);
        s.onOriginShift(shift);
    }
    bool bindPhysXTgsLinkFrame(int i,const btTransform& frame) override {
        if (!setActorToCom(i,frame).isOk()) return false;
        s.onComShift(unsigned(i));
        return true;
    }

    D6Status build(btPhysXTgsJointRows& out,bool simulation) {
        out.m_owner=this;
        out.m_rows.resize(0);
        out.m_breakForce=m_common.m_breakForce;
        out.m_breakTorque=m_common.m_breakTorque;
        if (!isEnabled() || !m_common.m_enabled || isPhysXBroken() || s.retired) return D6_OK;
        btPhysX1DConstraint rows[D6PREP_MAX_ROWS];
        btPhysXConstraintInvMassScale mass;
        unsigned n=0;
        if (simulation) {
            n=s.emit(rows,out.m_body0WorldOffset,D6PREP_MAX_ROWS,mass,
                     s.config.desc.extended_limits!=0,out.m_anchorA,out.m_anchorB);
            if (n>D6PREP_MAX_ROWS) return s.diag.lastStatus;
        } else {
            D6InputV1 x;
            D6BatchV1 batch;
            btQuaternion q;
            auto rc=s.inputFor(s.config,true,x,q);
            if (rc!=D6_OK) return rc;
            rc=s.build(x,rows,D6PREP_MAX_ROWS,mass,out.m_body0WorldOffset,
                       out.m_anchorA,out.m_anchorB,batch,s.backend(),false,n);
            if (rc!=D6_OK) return rc;

        }
        detail::publicRows(out,rows,n,mass,s.config.desc.limits_are_forces!=0);
        return D6_OK;
    }

    // Only a typed extension can replace an SI row suppressed by the host
    // response threshold. Leave ordinary rows entirely to the base adapter.
    // Optional preparation lifetime belongs to the typed joint. An old
    // session allocates nothing here and still follows its original path.
    bool groupScaled1D() const override {
        if(s.sweeps<0 || !s.latched || s.preparedRoute!=Backend::PGS || !s.advanced ||
           !s.advanced->valid || isBroken())return false;
        const auto& m=s.advanced->plan.active.mass_scale;
        return m.linear0!=1 || m.linear1!=1 || m.angular0!=1 || m.angular1!=1;
    }
#include "strict.inc"
#include "warm_seed.inc"
    static btScalar updateRow(btRowProgram& p,btSequentialImpulseConstraintSolver& si,
                              btSolverBody& a,btSolverBody& b,const btSolverConstraint& row) {
        auto& state=*static_cast<State*>(p.owner);
        if(p.failed || state.diag.lastStatus!=D6_OK)return 0;
        p.mode=p.groupScaled?D6R_SCALED:(state.rowStored?D6R_STORED:D6R_NATIVE);
        p.variant=p.groupScaled?unsigned(D6R_SCALAR):d6r::variant(si);
        p.previous=btScalar(row.m_appliedImpulse);
        const auto al=a.getDeltaLinearVelocity(),aa=a.getDeltaAngularVelocity();
        const auto bl=b.getDeltaLinearVelocity(),ba=b.getDeltaAngularVelocity();
        auto finite=[](const btVector3& v){
            return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
        };
        auto reject=[&](){
            row.m_appliedImpulse=p.previous;
            a.internalGetDeltaLinearVelocity()=al;a.internalGetDeltaAngularVelocity()=aa;
            b.internalGetDeltaLinearVelocity()=bl;b.internalGetDeltaAngularVelocity()=ba;
            p.failed=true;
            state.diag.lastStatus=D6_HOST_REJECTED;
            return btScalar(0);
        };
        if(!(row.m_jacDiagABInv>0) || !std::isfinite(row.m_jacDiagABInv) ||
           !std::isfinite(row.m_rhs) || !std::isfinite(p.previous) ||
           !std::isfinite(row.m_cfm) || !(row.m_lowerLimit<=row.m_upperLimit))return reject();
        try {
            if(state.jPolicy){
                if(!strictRow(state,p,a,b,row))return reject();
            }else p.residual=d6r::apply(si,a,b,row,int(p.mode),p.scale[0],p.scale[1]);
        } catch(...) {return reject();}
        p.total=btScalar(row.m_appliedImpulse);
        if(!std::isfinite(p.residual) || !std::isfinite(p.total) ||
           p.total<row.m_lowerLimit || p.total>row.m_upperLimit ||
           !finite(a.getDeltaLinearVelocity()) || !finite(a.getDeltaAngularVelocity()) ||
           !finite(b.getDeltaLinearVelocity()) || !finite(b.getDeltaAngularVelocity()))
            return reject();
        ++p.calls;
        return p.residual;
    }

    std::vector<btPrepared1D> prepared;
    btPrepared1D* prepared1D(int i) override {
        return i>=0 && size_t(i)<prepared.size()?&prepared[size_t(i)]:nullptr;
    }
    D6Status beginPreparation() {
        prepared.clear();
        if(s.sweeps<0 || !s.diag.hasLastBatch)return D6_OK;
        if(!s.advanced || !s.advanced->valid)return D6_HOST_REJECTED;
        auto* pair=btTwo::get(s.world);
        if(pair){
            if(!pair->owners.count(this) || s.preparedRoute!=Backend::PGS)return D6_UNSUPPORTED;
            s.openPhase();
            s.continuous=pair->continuous;
            if(s.continuous){
                if(!s.poses)s.poses.reset(new D6VBodyV2[2]);
                for(int k=0;k<2;++k){
                    auto& m=s.poses[k];m=D6VBodyV2{};
                    if(auto* b=s.ends[k].body)btTwo::copyPose(m.before,b->getCenterOfMassTransform());
                }
            }
            if(pair->ordered){
                if(!s.phasePrecision)s.phasePrecision=std::move(s.sparePrecision);
                if(!s.phasePrecision)s.phasePrecision.reset(new D6HTraceV2);
                auto& h=*s.phasePrecision;
                h=D6HTraceV2{};h.version=D6H_ABI_V2;h.size=sizeof h;
                h.policy=s.jPolicy;h.feedback_bytes=s.jPolicy==D6J_SOURCE32?4u:sizeof(btScalar);
            }else if(s.phasePrecision)s.sparePrecision=std::move(s.phasePrecision);
            pair->stage.push_back([this,pair](bool commit){phaseFeedback(*pair,commit);});
        }
        if(!pair && s.preparedRoute==Backend::PGS && s.sweeps && s.sweeps>=s.world->getSolverInfo().m_numIterations)
            return D6_INVALID;
        const auto& plan=s.advanced->plan;
        if(int(plan.active.count)!=m_prepared.m_rows.size())return D6_HOST_REJECTED;
        prepared.resize(plan.active.count);
        if(pair && pair->spatial==D6Z_RHS32 && plan.active.count){
            auto& masks=d6rhs::plan(*pair).axes;
            for(unsigned k=0;k<2;++k){
                auto* b=s.ends[k].body;
                if(!b || b->isStaticOrKinematicObject())continue;
                auto& axes=masks[b];
                for(unsigned i=0;i<plan.active.count;++i){
                    const auto& r=plan.active.rows[i];
                    axes.add(vec(k?r.linear1:r.linear0));
                    if(r.flags&D6_ANGULAR)axes.addSpin(vec(k?r.angular1:r.angular0));
                }
            }
        }
        if(pair && pair->ordered && plan.active.count){
            const unsigned n=pair->interleaved || pair->contacts || pair->spatial==D6Z_RHS32?sizeof(btScalar):s.phasePrecision->feedback_bytes;
            for(auto& e:s.ends)if(e.body && !e.body->isStaticOrKinematicObject()){
                auto& c=pair->cuts[e.body];
                c.bytes=btMax(c.bytes,n);
            }
        }
        // The common adapter has already built both anchor points. Only
        // linear locks use the correction on A; limits/drives use B's anchor.
        const auto& cb=m_prepared.m_anchorB;
        auto arm=[&](int k){
            if(!s.relativeBuild())return cb-vec(s.latest.body[k].p);
            const auto* v=s.spatial->arm[k];return btVector3(v[0],v[1],v[2]);
        };
        const btVector3 armA=arm(0),armB=arm(1);
        const btVector3 correctionA=m_prepared.m_anchorA-cb;
        for(unsigned i=0;i<plan.active.count;++i) {
            auto& v=prepared[i];
            if(s.common && s.common->options.flags) {
                v.cache.state=&s;v.cache.supply=State::supplyCache;
            }
            v.positionSweeps=pair?pair->positions:s.sweeps;
            v.arm[0]=armA;
            v.arm[1]=armB;
            v.correction[0]=correctionA;
            for(unsigned j=0;j<plan.source.count;++j) {
                const btScalar w=plan.weights[i][j];
                if(!w)continue;
                const auto& r=plan.source.rows[j];
                if(r.flags&D6_ANGULAR) {
                    v.spin[0]+=w*vec(r.angular0);
                    v.spin[1]-=w*vec(r.angular1);
                } else if(r.kind==D6_ROW_LINEAR_LOCK) {
                    v.locked[0]+=w*vec(r.linear0);
                    v.locked[1]-=w*vec(r.linear1);
                }
            }
            for(unsigned side=0;side<2;++side)
                for(auto* a:{&v.arm[side],&v.locked[side],&v.correction[side],&v.spin[side]})
                    for(int k=0;k<3;++k) if(!std::isfinite((*a)[k]))return D6_INVALID;
        }
        return D6_OK;
    }

    // Opted-in rigid SI rows only. convertJoint has already populated J.
    // Skip the host ERP/CFM assembly entirely for a selected row.
    bool prepareSI(btSolverConstraint& row,int i,const btContactSolverInfo& info,
                   const btSolverBody& a,const btSolverBody& b,btPrepared1D& out) {
        out.ready=false;
        if(!i && s.spatial && s.spatial->mode)
            if(auto* step=btTwo::get(s.world))s.spatial->order=step->ordinal++;
        auto reject=[&]() {
            row.m_lowerLimit=row.m_upperLimit=row.m_rhs=row.m_cfm=row.m_jacDiagABInv=0;
            row.m_overrideNumSolverIterations=0;
            s.diag.lastStatus=D6_HOST_REJECTED;
            return true; // Consume the failed row. Never fall through to Bullet ERP.
        };
        if (!s.latched || !s.advanced || !s.advanced->valid || i<0 ||
            unsigned(i)>=s.advanced->plan.active.count)
            return reject();
        const auto& plan=s.advanced->plan;
        const auto& v=plan.active.rows[i];
        const auto& scale=plan.active.mass_scale;
        const auto& ra=getRigidBodyA();
        const auto& rb=getRigidBodyB();
        const bool scaled=scale.linear0!=1 || scale.linear1!=1 ||
                          scale.angular0!=1 || scale.angular1!=1;
        const auto& la=row.m_contactNormal1;
        const auto& lb=row.m_contactNormal2;
        const auto& aa=row.m_relpos1CrossNormal;
        const auto& ab=row.m_relpos2CrossNormal;

        row.m_frictionIndex=i;
        row.m_linearResponseOffsetA=btScalar(scale.linear0)-1;
        row.m_linearResponseOffsetB=btScalar(scale.linear1)-1;
        const auto* step=btTwo::get(s.world);
        const bool island=step && step->spatial==D6Z_ISLAND32;
        btVector3 inertiaA,inertiaB;
        btScalar response;
        const auto unscaled=[&]() {
            btScalar r=(la*ra.getInvMass()).dot(la);
            r+=inertiaA.dot(aa);
            r+=(lb*rb.getInvMass()).dot(lb);
            r+=inertiaB.dot(ab);
            return r;
        };
        float base32=0;
        if(island){
            if(s.response64)return reject();
            response=island32::prepare(ra,rb,row,scale,scaled,plan.metric,base32);
        }else{
        inertiaA=ra.getInvInertiaTensorWorld()*aa;
        inertiaB=rb.getInvInertiaTensorWorld()*ab;
        row.m_angularComponentA=inertiaA*ra.getAngularFactor()*scale.angular0;
        row.m_angularComponentB=inertiaB*rb.getAngularFactor()*scale.angular1;
        if(s.response64){
            if(ra.isStaticOrKinematicObject())row.m_angularComponentA.setZero();
            if(rb.isStaticOrKinematicObject())row.m_angularComponentB.setZero();
        }
        // Preserve convertJoint's component order on the identity path.
        // Reuse the response actually applied by the scaled SI kernel on the
        // other path (D6Drive::finalizeSolverRow); never rescale G twice.
        response=s.response64 ? btScalar(0) : scaled ?
            la.length2()*ra.getInvMass()*scale.linear0+lb.length2()*rb.getInvMass()*scale.linear1+
            aa.dot(row.m_angularComponentA)+ab.dot(row.m_angularComponentB) : unscaled();
        }
        float r=0;
        d6e::Metric metric;
        if(s.response64){
            if(!d6n::environment())return reject();
            const auto endpoint=[&](const btRigidBody& body,const btVector3& l,const btVector3& j,
                                    const btVector3& iJ,double linearScale,double angularScale){
                if(!body.isStaticOrKinematicObject())
                    metric.add(l.length2()*body.getInvMass(),j.dot(iJ),linearScale,angularScale);
            };
            endpoint(ra,la,aa,inertiaA,scale.linear0,scale.angular0);
            endpoint(rb,lb,ab,inertiaB,scale.linear1,scale.angular1);
            response=btScalar(metric.response);
            if(!(response>getPhysXTgsSettings().m_minResponseThreshold))return reject();
        }else{
            r=detail::narrow(response);
            if (!(r>getPhysXTgsSettings().m_minResponseThreshold) || !std::isnormal(r) ||
                !std::isfinite(1.f/r) || !(1.f/r>0)) return reject();

            // The plan preflights J*I*J. A component-wise scaled G can round
            // across the original float threshold, so check the live row too.
            const float epsilon=std::numeric_limits<float>::epsilon();
            if (r<=epsilon || plan.classification[i]==D6_RESPONSE_TINY) {
                if (!scaled || !s.config.desc.allow_small_scaled_response) return reject();
                const btScalar native=island?btScalar(base32):unscaled();
                if (!std::isfinite(native) || !(native>epsilon)) return reject();
            } else if (plan.classification[i]!=D6_RESPONSE_REGULAR) return reject();

        }

        // SI folds the start velocity into both constants. Exclude all solver
        // deltas (including warm starts), but include the scheduled loads.
        const btVector3 zero(0,0,0);
        const bool source=s.phasePrecision && s.jPolicy==D6J_SOURCE32;
        auto dot=[&](const btVector3& j,const btVector3& base,const btVector3& ext)->btScalar{
            if(!source)return j.dot(base+ext);
            auto term=[&](int k){
                return d6j::value<float>(j[k])*(d6j::value<float>(base[k])+d6j::value<float>(ext[k]));
            };
            return (term(0)+term(1))+term(2);
        };
        auto plus=[&](btScalar x,btScalar y)->btScalar{return source?btScalar(float(x)+float(y)):x+y;};
        const auto speedA=plus(dot(la,ra.getLinearVelocity(),a.m_originalBody?a.m_externalForceImpulse:zero),
                               dot(aa,ra.getAngularVelocity(),a.m_originalBody?a.m_externalTorqueImpulse:zero));
        const auto speedB=plus(dot(lb,rb.getLinearVelocity(),b.m_originalBody?b.m_externalForceImpulse:zero),
                               dot(ab,rb.getAngularVelocity(),b.m_originalBody?b.m_externalTorqueImpulse:zero));
        const auto speed=plus(speedA,speedB);
        const btScalar dt=info.m_timeStep;
        D6EResultV2 live{};
        btScalar lower,upper;
        if(s.response64){
            const auto& policy=s.config.desc;
            if(!d6e::coefficients(v,scale,metric,dt,speed,plan.limits_are_forces,
                policy.allow_small_spring,policy.allow_small_scaled_response,live))return reject();
            lower=btScalar(live.lower);upper=btScalar(live.upper);
        }else{
            D6CoefficientsV1 c{};
            if (s.session.policy()->coefficients(&v,detail::narrow(dt),r,detail::narrow(speed),
                                                 s.config.desc.allow_small_spring,&c)!=D6_OK ||
                !std::isfinite(c.constant) || !std::isfinite(c.unbiased) ||
                !std::isfinite(c.inverse_diagonal) || !(c.inverse_diagonal>0) ||
                !std::isfinite(c.cfm)) return reject();

            // Bounds always originate in the unconverted active row. Use the
            // physical step directly, avoiding a reciprocal round trip or dt^2.
            const float factor=(plan.limits_are_forces && (v.flags&D6_DRIVE_LIMIT))?detail::narrow(dt):1.f;
            lower=btScalar(v.min_impulse*factor);
            upper=btScalar(v.max_impulse*factor);
            live.position_rhs=c.constant;live.velocity_rhs=c.unbiased;
            live.inverse_diagonal=c.inverse_diagonal;live.cfm=c.cfm;
        }
        if (!std::isfinite(lower) || !std::isfinite(upper) || lower>upper) return reject();
        row.m_lowerLimit=btMax(-getBreakingImpulseThreshold(),lower);
        row.m_upperLimit=btMin( getBreakingImpulseThreshold(),upper);
        if (row.m_lowerLimit>row.m_upperLimit) return reject();
        row.m_rhs=btScalar(live.position_rhs);
        row.m_jacDiagABInv=btScalar(live.inverse_diagonal);
        row.m_cfm=btScalar(live.cfm);
        out.program.run=updateRow;
        out.program.owner=&s;
        out.program.scale[0]=scale.linear0;
        out.program.scale[1]=scale.linear1;
        out.dt=out.h=dt;
        out.response=response;
        out.initialSpeed=speed;
        out.kinematicSpeed=(ra.isKinematicObject()?speedA:btScalar(0))+
                           (rb.isKinematicObject()?speedB:btScalar(0));
        out.targetVelocity=v.velocity_target;
        out.velocityMultiplier=-row.m_jacDiagABInv;
        out.lower=row.m_lowerLimit; out.upper=row.m_upperLimit;
        out.inverseDiagonal=row.m_jacDiagABInv; out.cfm=row.m_cfm;
        out.positionRhs=row.m_rhs; out.velocityRhs=btScalar(live.velocity_rhs);
        out.positionCount=out.velocityCount=0;
        out.lastPositionRhs=out.lastVelocityRhs=0;
        out.positionImpulse=out.velocityImpulse=0;
        out.ready=true;
        return true;
    }

    bool finalizeExtensionRow(btSolverConstraint& row,int i,const btContactSolverInfo& info,
                              const btSolverBody& a,const btSolverBody& b) override {
        if(s.sweeps>=0 && s.latched) {
            if(auto* p=prepared1D(i))return prepareSI(row,i,info,a,b,*p);
            s.diag.lastStatus=D6_HOST_REJECTED;
            row.m_lowerLimit=row.m_upperLimit=row.m_rhs=row.m_jacDiagABInv=0;
            return true;
        }
        if (!btPhysXOrdinaryRigidJoint::finalizeExtensionRow(row,i,info,a,b)) return false;
        if (!s.advanced || !s.advanced->valid || !s.latched || i<0 ||
            unsigned(i)>=s.advanced->plan.active.count ||
            s.advanced->plan.classification[i]!=D6_RESPONSE_TINY) return true;
        const auto& p=s.advanced->plan;
        const auto& v=p.active.rows[i];
        const auto response=row.m_contactNormal1.dot(row.m_contactNormal1*a.internalGetInvMass()*
                                    (1+row.m_linearResponseOffsetA))+
            row.m_contactNormal2.dot(row.m_contactNormal2*b.internalGetInvMass()*
                                    (1+row.m_linearResponseOffsetB))+
            row.m_relpos1CrossNormal.dot(row.m_angularComponentA)+
            row.m_relpos2CrossNormal.dot(row.m_angularComponentB);
        const auto speed=row.m_contactNormal1.dot(getRigidBodyA().getLinearVelocity()+a.m_externalForceImpulse)+
            row.m_contactNormal2.dot(getRigidBodyB().getLinearVelocity()+b.m_externalForceImpulse)+
            row.m_relpos1CrossNormal.dot(getRigidBodyA().getAngularVelocity()+a.m_externalTorqueImpulse)+
            row.m_relpos2CrossNormal.dot(getRigidBodyB().getAngularVelocity()+b.m_externalTorqueImpulse);
        D6EResultV2 live{};
        bool valid=false;
        if(s.response64){
            const auto& ma=p.active.mass_scale;
            const auto& policy=s.config.desc;
            d6e::Metric m;
            const auto add=[&](const btRigidBody& rb,const btVector3& l,const btVector3& j,
                               double linearScale,double angularScale){
                if(!rb.isStaticOrKinematicObject())
                    m.add(l.length2()*rb.getInvMass(),j.dot(rb.getInvInertiaTensorWorld()*j),linearScale,angularScale);
            };
            add(getRigidBodyA(),row.m_contactNormal1,row.m_relpos1CrossNormal,ma.linear0,ma.angular0);
            add(getRigidBodyB(),row.m_contactNormal2,row.m_relpos2CrossNormal,ma.linear1,ma.angular1);
            m.response=response; // Actual SI response including the represented scale offset.
            valid=response>getPhysXTgsSettings().m_minResponseThreshold &&
                d6e::coefficients(v,ma,m,info.m_timeStep,speed,p.limits_are_forces,policy.allow_small_spring,
                                  policy.allow_small_scaled_response,live);
        }else{
            D6CoefficientsV1 c{};
            const float r=detail::narrow(response);
            valid=r>getPhysXTgsSettings().m_minResponseThreshold && std::isnormal(r) &&
                std::isfinite(1.f/r) && s.session.policy()->coefficients(&v,detail::narrow(info.m_timeStep),
                    r,detail::narrow(speed),s.config.desc.allow_small_spring,&c)==D6_OK;
            live.position_rhs=c.constant;live.inverse_diagonal=c.inverse_diagonal;live.cfm=c.cfm;
        }
        if(!valid){
            row.m_lowerLimit=row.m_upperLimit=row.m_rhs=row.m_jacDiagABInv=0;
            s.diag.lastStatus=D6_HOST_REJECTED;
            return true;
        }
        const btScalar scale=(p.limits_are_forces && (v.flags&D6_DRIVE_LIMIT))?info.m_timeStep:btScalar(1);
        row.m_lowerLimit=btMax(-getBreakingImpulseThreshold(),btScalar(v.min_impulse)*scale);
        row.m_upperLimit=btMin(getBreakingImpulseThreshold(),btScalar(v.max_impulse)*scale);
        row.m_rhs=btScalar(live.position_rhs);
        row.m_jacDiagABInv=btScalar(live.inverse_diagonal);
        row.m_cfm=btScalar(live.cfm);
        return true;
    }
    // Stage feedback in impulse units. Only commit after integration and
    // the post-tick return, before the host publishes its break events.
    void phaseFeedback(btTwo::Session& call,bool commit){
        auto& t=*s.phase;
        if(!commit && call.spatial==D6Z_RHS32 && !call.native){
            // SI has already applied its final increments. Round the position
            // snapshot and final spin independently before the host swaps them.
            // A free rotational component excludes the full vector. This is
            // idempotent when several joints share an endpoint.
            auto& p=d6rhs::plan(call);
            for(auto& end:s.ends){
                auto* b=end.body;
                auto i=p.axes.find(b);
                auto m=p.motion.find(b);
                if(i==p.axes.end() || m==p.motion.end())continue;
                auto spin=b->getAngularVelocity();
                auto& motion=m->second.angular;
                if(!i->second.axial(motion) || !i->second.axial(spin))continue;
                for(int axis=0;axis<3;++axis){
                    spin[axis]=float(spin[axis]);
                    motion[axis]=float(motion[axis]);
                    if(!std::isfinite(spin[axis]) || !std::isfinite(motion[axis]))
                        throw std::domain_error("invalid angular snapshot");
                }
                b->setAngularVelocity(spin);
            }
        }
        if(commit){
            if(call.spatial==D6Z_RHS32 && s.spatial){
                auto& p=d6rhs::plan(call);
                s.spatial->position_bytes=8;
                s.spatial->reserved=0;
                for(int k=0;k<2;++k)if(p.motion.count(s.ends[k].body))
                    {
                        auto it=p.axes.find(s.ends[k].body);
                        s.spatial->reserved|=p.mask(s.ends[k].body)<<(3*k);
                        if(it!=p.axes.end() && it->second.rotated)s.spatial->reserved|=1u<<(6+k);
                    }
            }
            for(unsigned k=0;k<2;++k){
                if(call.ordered){
                    auto pos=call.cuts.find(s.ends[k].body);
                    if(pos!=call.cuts.end()){
                        auto& o=s.phasePrecision->body[k];
                        o.bytes=pos->second.bytes;o.mask=pos->second.mask;
                        std::memcpy(o.sample,pos->second.sample,sizeof o.sample);
                    }
                }
                auto it=call.motion.find(s.ends[k].body);
                if(it==call.motion.end() || !it->second.integrated)continue;
                const auto& m=it->second;
                t.integrated|=1u<<k;
                if(call.continuous && s.ends[k].body){
                    auto& frame=s.poses[k];auto* body=s.ends[k].body;
                    frame.bytes=btTwo::width(call,body);frame.valid=1;
                    btTwo::copyPose(frame.after,body->getCenterOfMassTransform());
                    const auto& inv=body->getInvInertiaTensorWorld();
                    for(unsigned a=0;a<3;++a)for(unsigned b=0;b<3;++b)
                        frame.inverse[a*3+b]=inv[a][b];
                }
                for(unsigned axis=0;axis<3;++axis){
                    t.position_linear[k][axis]=m.linear[axis];t.position_angular[k][axis]=m.angular[axis];
                    t.final_linear[k][axis]=m.finalLinear[axis];t.final_angular[k][axis]=m.finalAngular[axis];
                }
            }
            btPhysXTgsFeedback result;
            result.m_forceA=m_feedback.m_appliedForceBodyA;result.m_forceB=m_feedback.m_appliedForceBodyB;
            result.m_torqueA=m_feedback.m_appliedTorqueBodyA;result.m_torqueB=m_feedback.m_appliedTorqueBodyB;
            result.m_linearImpulse=m_linearImpulse;result.m_angularImpulse=m_angularImpulse;
            result.m_broken=t.broken;
            onPhysXTgsFeedback(result);
            if(t.broken)setEnabled(false);
            t.completed=s.diag.completed+1;
            return;
        }
        t.version=D6T_ABI_V2;t.size=sizeof t;t.flags=call.flags;t.stored=s.rowStored;
        t.position_iterations=call.positions;t.velocity_iterations=call.velocities;t.dt=s.duration;
        t.count=unsigned(prepared.size());
        const bool wide=call.ordered && s.phasePrecision->feedback_bytes==8;
        if(call.ordered && !d6n::environment())throw std::runtime_error("changed phase rounding");
        btVector3 totalL(0,0,0),totalA(0,0,0),totalLB(0,0,0),totalAB(0,0,0);
        float totals[D6PREP_MAX_ROWS]{};
        for(unsigned i=0;i<t.count;++i){
            const auto& p=prepared[i];
            auto it=call.history.find(&p);
            const auto finalTotal=call.single?p.positionImpulse:p.velocityImpulse;
            if(it==call.history.end() || p.positionCount!=(call.single?call.velocities:call.positions) ||
               p.velocityCount!=(call.single?0:call.velocities) ||
               p.program.calls!=unsigned(call.positions+call.velocities) || !p.ready || p.program.failed || !std::isfinite(finalTotal))
                throw std::runtime_error("incomplete phase");
            const auto& pair=it->second;
            if(pair.positionApplied)t.position_seed_rows|=1u<<i;
            if(pair.velocityApplied)t.velocity_seed_rows|=1u<<i;
            if(call.single)
                t.rows[i]={0,0,pair.velocity,finalTotal,0,p.lastPositionRhs,p.lower,p.upper};
            else
                t.rows[i]={pair.position,p.positionImpulse,pair.velocity,finalTotal,
                           p.lastPositionRhs,p.lastVelocityRhs,p.lower,p.upper};
            if(!wide)totals[i]=detail::narrow(finalTotal);
            const auto& r=m_prepared.m_rows[int(i)];
            if(!r.m_outputForce)continue;
            if(call.ordered){
                auto accumulate=[&](btVector3& acc,const btVector3& jac){
                    for(int k=0;k<3;++k){
                        if(wide)acc[k]+=jac[k]*finalTotal;
                        else acc[k]=float(acc[k])+float(jac[k])*totals[i];
                    }
                };
                accumulate(totalL,r.m_linearA);accumulate(totalA,r.m_angularA);
                accumulate(totalLB,r.m_linearB);accumulate(totalAB,r.m_angularB);
                continue;
            }
            const auto impulse=finalTotal;
            const auto force=impulse/s.duration;
            m_feedback.m_appliedForceBodyA+=r.m_linearA*force;
            m_feedback.m_appliedForceBodyB+=r.m_linearB*force;
            m_feedback.m_appliedTorqueBodyA+=r.m_angularA*force;
            m_feedback.m_appliedTorqueBodyB+=r.m_angularB*force;
        }
        if(call.ordered){
            const auto inv=wide?btScalar(1)/s.duration:btScalar(1.f/float(s.duration));
            if(!std::isfinite(inv))throw std::runtime_error("invalid phase dt");
            auto force=[&](btVector3 x){
                for(int k=0;k<3;++k)x[k]=wide?x[k]*inv:btScalar(float(x[k])*float(inv));
                return x;
            };
            m_feedback.m_appliedForceBodyA=force(totalL);m_feedback.m_appliedTorqueBodyA=force(totalA);
            m_feedback.m_appliedForceBodyB=force(totalLB);m_feedback.m_appliedTorqueBodyB=force(totalAB);
        }
        if(wide){
            // Accumulate COM impulses first. Shift the torque once at the anchor.
            m_linearImpulse=totalL;
            m_angularImpulse=totalA-vec(s.batch.body0_world_offset).cross(totalL);
            const auto f=m_common.m_breakForce, a=m_common.m_breakTorque;
            const auto disabled=std::numeric_limits<float>::max();
            t.broken=(f<disabled || a<disabled) &&
                (m_linearImpulse.length()>f*s.duration || m_angularImpulse.length()>a*s.duration);
        }else{
        auto threshold=[](btScalar x) {
            return d6n::breakLimit(x);
        };
        D6Vec3 linear{},angular{};bool broken=false;
        if(!d6t::evaluate(s.advanced->plan.active,s.batch.body0_world_offset,totals,detail::narrow(s.duration),
            threshold(m_common.m_breakForce),threshold(m_common.m_breakTorque),linear,angular,broken))
            throw std::runtime_error("invalid original D6 feedback");
        m_linearImpulse=vec(linear);m_angularImpulse=vec(angular);t.broken=broken;
        }
        for(int i=0;i<3;++i){
            t.linear_impulse[i]=m_linearImpulse[i];t.angular_impulse[i]=m_angularImpulse[i];
            if(!std::isfinite(m_linearImpulse[i]/s.duration) || !std::isfinite(m_angularImpulse[i]/s.duration) ||
               !std::isfinite(m_feedback.m_appliedForceBodyA[i]) || !std::isfinite(m_feedback.m_appliedForceBodyB[i]) ||
               !std::isfinite(m_feedback.m_appliedTorqueBodyA[i]) || !std::isfinite(m_feedback.m_appliedTorqueBodyB[i]))
                throw std::runtime_error("invalid feedback");
        }
    }
    void onExtensionRowSolved(int index,btScalar impulse,btScalar dt) override {
        if(s.phase)return; // committed after both phases and post-tick
        btPhysXOrdinaryRigidJoint::onExtensionRowSolved(index,impulse,dt);
        if (s.advanced && s.latched && dt==s.duration && s.preparedRoute==Backend::PGS &&
            index>=0 && unsigned(index)<s.advanced->plan.active.count && !s.advanced->ordinarySI) {
            s.advanced->totals[index]=detail::narrow(impulse);
            s.advanced->mask|=1u<<index;
        }
    }
    // Mirror the pinned ordinary joint reset, preserving the aligned array
    // in the adapter-owned D6 subtype. All other state remains per-step.
    void flush() {
        m_prepared.m_rows.resize(0);
        m_linearImpulse.setZero();
        m_angularImpulse.setZero();
        m_feedback.m_appliedForceBodyA.setZero();
        m_feedback.m_appliedForceBodyB.setZero();
        m_feedback.m_appliedTorqueBodyA.setZero();
        m_feedback.m_appliedTorqueBodyB.setZero();
        m_status=btConstraintStatus();
    }
    D6Status latch() {
        flush();
        const auto rc=build(m_prepared,true);
        if (rc!=D6_OK) {
            m_status=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"external D6 preparation failed");
            return rc;
        }
        onPhysXTgsFeedback(btPhysXTgsFeedback());
        if(auto status=beginPreparation())return status;
        s.latched=true;
        return D6_OK;
    }
    void prepareRows() override {
        // SI's getInfo1 and getInfo2 must see exactly the snapshot from latch().
        if (s.latched) return;
        flush();
        if (build(m_prepared,false)!=D6_OK)
            m_status=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"external D6 inspection failed");
    }
    bool getPhysXTgsJointRows(btPhysXTgsJointRows& out) override {
        if (s.latched) { out=m_prepared; return true; }
        if (s.manager && s.manager->stepping_ && !s.world->getConstraintLifecycle().busy()) {
            // The world's category probe runs even on zero-step calls. Do
            // not enter the provider here. Real errors stop both routes in latch.
            out.m_owner=this;
            out.m_rows.resize(0);
            return s.attached();
        }
        return build(out,false)==D6_OK;
    }
};

void Joint::State::invalidate() {
    if(!phase || !phase->broken || !owner()->isBroken())retirePhase();
    dropCache(D6_REUSE_PARAMETERS_CHANGED);
    rowSample=false;
    if (advanced) {
        advanced->cache.valid=0;
        advanced->reusable=false;
        advanced->info=CacheInfo();
        advanced->valid=false;
    }
    latched=false;
    if (typed) static_cast<Reference*>(typed.get())->flush();
    owner()->internalSetAppliedImpulse(0);
    // Clearing the latest feedback does not repair a broken host joint.
    owner()->onPhysXTgsFeedback(btPhysXTgsFeedback());
}

bool Joint::State::setReferenceFrames(const Parameters& p) {
    return static_cast<Reference*>(typed.get())->configure(p);
}
D6Status Joint::State::attachReference(Backend route) {
    typed.reset(new Reference(*this));
    if (advanced) {
        auto settings=typed->getPhysXTgsSettings();
        settings.m_disablePreprocessing=true;
        if (!typed->setPhysXTgsSettings(settings)) return D6_HOST_REJECTED;
    }
    for (int i=0;i<2;++i)
        if (!typed->setActorToCom(i,transform(ends[i].actorInCom)).isOk()) return D6_INVALID;
    if (!setReferenceFrames(config)) return D6_INVALID;
    world->addConstraint(typed.get(),true);
    if (!world->setConstraintBackend(typed.get(),host(route)).isOk()) {
        world->removeConstraint(typed.get());
        return D6_HOST_REJECTED;
    }
    return D6_OK;
}
D6Status Joint::State::latchReference() {
    return static_cast<Reference*>(typed.get())->latch();
}

bool World::containsId(uint64_t id) const noexcept {
    for (const auto& s:handles_) if (s->diag.id==id) return true;
    return false;
}
void World::forget(Joint::State* item) noexcept {
    if (cacheSolver_) {
        for (auto it=cacheOwners_.begin();it!=cacheOwners_.end();++it)
            if (it->second==item) { cacheOwners_.erase(it); break; }
    }
    const auto it=std::find_if(handles_.begin(),handles_.end(),
        [item](const std::shared_ptr<Joint::State>& h){return h.get()==item;});
    if (it!=handles_.end()) handles_.erase(it);
}
bool World::referenced(btTypedConstraint* ref,bool disconnect) {
    bool found=false;
    for (int i=getNumConstraints()-1;i>=0;--i) {
        auto* c=getConstraint(i);
        const bool gear=c->getConstraintType()==PHYSX_GEAR_CONSTRAINT_TYPE;
        if (!gear && c->getConstraintType()!=PHYSX_RACK_AND_PINION_CONSTRAINT_TYPE) continue;
        auto* coupling=static_cast<btPhysXCouplingConstraint*>(c);
        if (coupling->getReference(0)!=ref && coupling->getReference(1)!=ref) continue;
        if (!disconnect) return true;
        found=true;
        btPhysXTgsDynamicsWorld::removeConstraint(c);
        if (gear) static_cast<btPhysXGearConstraint*>(c)->setHinges(nullptr,nullptr);
        else static_cast<btPhysXRackAndPinionConstraint*>(c)->setJoints(nullptr,nullptr);
    }
    return found;
}
void World::removeConstraint(btTypedConstraint* c) {
    if (!c || getConstraintLifecycle().busy()) return;
    for (auto& h:handles_) if (h->typed.get()==c) {
        auto pin=h;
        referenced(c,true);
        btPhysXTgsDynamicsWorld::removeConstraint(c);
        pin->onConstraintRelease();
        pin->typed.reset();
        return;
    }
    btPhysXTgsDynamicsWorld::removeConstraint(c);
}
void World::removeRigidBody(btRigidBody* b) {
    if (!b || getConstraintLifecycle().busy()) return;
    for (size_t i=handles_.size();i>0;--i) {
        auto* c=handles_[i-1]->typed.get();
        if (c && (&c->getRigidBodyA()==b || &c->getRigidBodyB()==b)) removeConstraint(c);
    }
    btPhysXTgsDynamicsWorld::removeRigidBody(b);
}
void World::collect() noexcept {
    for (size_t i=handles_.size();i>0;--i) {
        auto h=handles_[i-1];
        if (h->typed && h->retired) removeConstraint(h->typed.get());
    }
}
World::~World() {
    dropRestored(true);
    // Custom constraints are owned by the base lifecycle. Detach its observer
    // before destruction of this class's vector. Typed constraints are ours.
    while (!handles_.empty()) {
        auto h=handles_.back();
        if (h->typed) removeConstraint(h->typed.get());
        else { h->manager=nullptr; handles_.pop_back(); }
    }
}

int World::stepSimulation(btScalar dt,int maxSteps,btScalar fixedDt) {
    if (stepping_ || getConstraintLifecycle().busy()) return -1;
    // Reuse an existing Step 5 observation window when the caller requested
    // one. Otherwise bind exactly one inert observer for this public call.
    if(!btCacheHooksActive(this))for(const auto& h:handles_)
        if(btTwo::get(this) || (h->common && h->common->options.flags)){
            struct Idle:btSolverHooks{
                btSolverRowKey identify(const btTypedConstraint&,int) override{return {};}
                bool batch(const btSolverEvent&,const btSolverBatch&) override{return true;}
            } idle;
            return btStepWithSolverHooks(*this,idle,dt,maxSteps,fixedDt);
        }
    status_=D6_OK;
    started_=true;
    stepping_=true;
    // Use the original rejection path to clear prior batches, status and caches.
    btScalar hostTime;float sourceTime;
    const bool validTime=handles_.empty() || (std::isfinite(dt) && dt>=0 &&
        (dt==0 || d6n::step(maxSteps>0?fixedDt:dt,hostTime,sourceTime)));
    const int steps=validTime?btPhysXTgsDynamicsWorld::stepSimulation(dt,maxSteps,fixedDt):-1;
    stepping_=false;
    dropRestored(false);
    if (steps<0 && status_==D6_OK) {
        // The host rejected the request before entering the substep hook.
        status_=D6_HOST_REJECTED;
        for (auto& h:handles_) {
            h->diag.hasLastBatch=false;
            h->diag.lastStatus=status_;
            if (h->advanced) h->invalidate();
        }
    }
    return status_==D6_OK?steps:-1;
}
void World::internalSingleStepSimulation(btScalar dt) {
    if (status_!=D6_OK || !getTgsStatus().isOk()) return;
    for (auto& h:handles_) h->checkpoint(dt);
    // Typed constraints have no connector callback. Validate them here, before
    // the first solver is run, including worlds containing only SI constraints.
    for (auto& h:handles_) if (h->typed) {
        auto* c=h->typed.get();
        if (!c->isEnabled() || c->isBroken() || !getConstraintLifecycle().isConstraintInSimulation(*c)) continue;
        status_=h->latchReference();
        if (status_!=D6_OK) break;
    }
    if (status_==D6_OK) {
        btPhysXTgsDynamicsWorld::internalSingleStepSimulation(dt);
        if (!getTgsStatus().isOk()) {
            status_=D6_HOST_REJECTED;
            for (auto& h:handles_) if (h->diag.lastStatus!=D6_OK && h->diag.lastStatus!=D6_HOST_REJECTED) {
                status_=h->diag.lastStatus;
                break;
            }
        }
    }
    if (status_==D6_OK) for (auto& h:handles_) if (h->diag.lastStatus!=D6_OK) {
        status_=h->diag.lastStatus;
        break;
    }
    for (auto& h:handles_) h->finish(status_==D6_OK,dt);
}
}
}
