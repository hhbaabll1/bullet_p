#include <climits>
#include "attempt.hpp"
thread_local d6lr::Attempt* d6lr::current=nullptr;
// D6Adapter special-contact-v2 private derivative
#include "special.hpp"
#include <stdexcept>
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//  * Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//  * Neither the name of NVIDIA CORPORATION nor the names of its
//    contributors may be used to endorse or promote products derived
//    from this software without specific prior written permission.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS ''AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
// Copyright (c) 2008-2025 NVIDIA Corporation. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
// Scalar rigid-body 1D TGS adaptation of PhysX 5.6.1
// DyTGSContactPrep.cpp and DyCpuGpu1dConstraint.h.
#include "btPhysXTgsDynamicsWorld.h"
#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>
#include "BulletDynamics/ConstraintSolver/btSolverHooksInternal.h"
#include <memory>
#include <unordered_map>
#include "btPhysXTgsNativeMath.h"
#include "btPhysXTgsStep.h"
#include "btPhysXTgsRigidJointBlock.h"
#include "BulletDynamics/ConstraintSolver/btPhysXJointTgsCommon.h"
#include "BulletDynamics/ConstraintSolver/btPhysXTgsJointRows.h"
#include "BulletDynamics/ConstraintSolver/btTypedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h"

#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>
#include <BulletDynamics/ConstraintSolver/btSolverConstraint.h>
#include <vector>

unsigned btTwo::tgsHistoryVersion(){return 0x00020000u;}
thread_local const btPhysXTgsDynamicsWorld* btTwo::protectedWorld=nullptr;
unsigned btTwo::lifecycleVersion(){return 0x00020000u;}
unsigned btTwo::contactVersion(){return 0x00020000u;}
#include "providers.hpp"
namespace btBackendDetail {
class PreparedSweeps {
    struct Row {
        btSolverConstraint* solver;
        btPrepared1D* state;
        bool position;
    };
    std::vector<btRowProgram*> programs;
    std::vector<Row> selected;
    void indexPrograms(btAlignedObjectArray<btSolverConstraint>& pool,btTypedConstraint** joints,int count) {
        programs.clear();
        if(selected.empty())return;
        // Inspect enabled group members, even a scaled member with zero rows.
        bool scaled=false;
        for(int i=0;i<count && !scaled;++i) {
            if(!joints[i] || !joints[i]->isEnabled())continue;
            const auto* p=dynamic_cast<const btProgramSource*>(joints[i]);
            scaled=p && p->groupScaled1D();
        }
        programs.resize(pool.size(),nullptr);
        for(auto& e:selected) {
            auto& p=e.state->program;
            if(!p.run)continue;
            p.groupScaled=scaled;
            programs[e.solver-&pool[0]]=&p;
        }
    }
    int firstVelocity;
public:
    PreparedSweeps() : firstVelocity(0) {}

    btRowProgram* const* index() const {return programs.empty()?nullptr:programs.data();}
    void bind(btAlignedObjectArray<btSolverConstraint>& pool,btTypedConstraint** joints,int count) {
        selected.clear();
        firstVelocity=0;
        // convertJoints emits contiguous rows for each owner. A shuffle only
        // permutes the index array. Resolve the owner once per block.
        btIdle::Providers negative;
        btTypedConstraint* last=nullptr;
        btBackendPreparation* extension=nullptr;
        for (int i=0;i<pool.size();++i) {
            btSolverConstraint& row=pool[i];
            auto* owner=static_cast<btTypedConstraint*>(row.m_originalContactPoint);
            if (owner!=last) {
                last=owner;
                extension=negative.find(owner);
            }
            if (!extension) continue;
            auto* state=extension->prepared1D(row.m_frictionIndex);
            if (!state || !state->ready) continue;
            selected.push_back(Row{&row,state,true});
            if (state->positionSweeps>firstVelocity &&
                state->positionSweeps<row.m_overrideNumSolverIterations)
                firstVelocity=state->positionSweeps;
        }
        indexPrograms(pool,joints,count);
    }
    bool mayConverge(int iteration) const { return iteration>=firstVelocity; }

    // Enter before solveSingleIteration, hence before any read-only observer
    // or custom kernel. The phase transition never resets accumulated impulses.
    void begin(int iteration,bool interleaved,bool position) {
        for (auto& e:selected) {
            auto& r=*e.solver;
            if (iteration>=r.m_overrideNumSolverIterations) continue;
            auto& p=*e.state;
            const bool pos=interleaved ? position :
                (p.positionSweeps==0 || iteration<p.positionSweeps);
            if (pos!=e.position) {
                r.m_rhs=pos?p.positionRhs:p.velocityRhs;
                e.position=pos;
            }
            if (pos) p.lastPositionRhs=r.m_rhs;
            else p.lastVelocityRhs=r.m_rhs;
        }
    }
    void finish(int iteration) {
        for (const auto& e:selected) {
            const auto& r=*e.solver;
            if (iteration>=r.m_overrideNumSolverIterations) continue;
            auto& p=*e.state;
            if (e.position) {
                ++p.positionCount;
                p.positionImpulse=btScalar(r.m_appliedImpulse);
            } else {
                ++p.velocityCount;
                p.velocityImpulse=btScalar(r.m_appliedImpulse);
            }
        }
    }
};
}
#include "BulletCollision/BroadphaseCollision/btDispatcher.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletCollision/CollisionDispatch/btSimulationIslandManager.h"
#include "LinearMath/btMinMax.h"
#include "../PhysXGeometry/upstream/physx/source/common/src/CmUtils.h"
#include <cmath>

// The pinned SIMD solver calculates diagnostics with FDivFast, independently
// of the precision used for advancing the scene. Keep SIMD headers private.
static float cpuResidual(btScalar deltaImpulse,btScalar multiplier)
{
    using namespace physx::aos;
    float value=0;
    if (float(multiplier)!=0)
        FStore(FDivFast(FLoad(float(deltaImpulse)),FLoad(float(multiplier))),&value);
    return value;
}

void btPhysXTgsRowConstants::recordResidual(bool position, btScalar deltaImpulse, btScalar multiplier)
{
    const float value=cpuResidual(deltaImpulse,multiplier);
    (position ? residual.positionIterationResidual : residual.velocityIterationResidual) = value * value;
}

void btPhysXCpuResidual::add(btScalar change,btScalar multiplier)
{
    const float value=cpuResidual(change,multiplier);
    m_sumSquares+=value*value;
    m_maxResidual=btMax(m_maxResidual,btFabs(btScalar(value)));
    ++m_count;
}

// Bullet's SI solver keeps velocities in btSolverBody while the TGS joint
// adapter operates on btRigidBody. Exchange the *current* velocity after each
// iteration, without repeating gravity integration or discarding warmstarts.
#include "BulletDynamics/ConstraintSolver/btSolverHooksInternal.h"
// Optional substep boundary. Keep external callbacks out of ordinary calls.
// Restore dynamic rigid body kinematics on hook rejection. This guard does
// not undo caller callbacks, contact manifolds or earlier successful substeps.
namespace btHook {
struct RigidCheckpoint {
    btRigidBody* b;
    btTransform pose,interpolation;
    btQuaternion rotation;
    btVector3 v,w,iv,iw;
    int flags,activation;
    btScalar time;
    explicit RigidCheckpoint(btRigidBody* p)
        :b(p),pose(p->getCenterOfMassTransform()),interpolation(p->getInterpolationWorldTransform()),
         rotation(p->getCenterOfMassRotation()),v(p->getLinearVelocity()),w(p->getAngularVelocity()),
         iv(p->getInterpolationLinearVelocity()),iw(p->getInterpolationAngularVelocity()),
         flags(p->getFlags()),activation(p->getActivationState()),time(p->getDeactivationTime()){}
    void restore()const {
        b->setCompanionId(-1);
        b->setFlags(flags);
        if(!b->isStaticOrKinematicObject()){
            if(btMatrix3x3(rotation)==pose.getBasis())b->setCenterOfMassPose(pose.getOrigin(),rotation);
            else b->setCenterOfMassTransform(pose);
            b->setLinearVelocity(v);b->setAngularVelocity(w);
            b->setInterpolationWorldTransform(interpolation);
            b->setInterpolationLinearVelocity(iv);b->setInterpolationAngularVelocity(iw);
            b->forceActivationState(activation);b->setDeactivationTime(time);
        }
    }
};
struct WorldScope {
    Run& r;
    std::vector<RigidCheckpoint> checkpoints;
    WorldScope(Run& run,btPhysXTgsDynamicsWorld& w):r(run){
        checkpoints.reserve(w.getNumCollisionObjects());
        for(int i=0;i<w.getNumCollisionObjects();++i)
            if(btRigidBody* body=btRigidBody::upcast(w.getCollisionObjectArray()[i]))checkpoints.emplace_back(body);
        r.owners.clear();r.names.clear();r.keys.clear();
        r.siPhase=BT_HOOK_SINGLE;r.mixed=false;r.solver=w.getConstraintSolver();
        ++r.substep;r.inside=true;
    }
    void reject(){for(const auto& s:checkpoints)s.restore();}
    ~WorldScope(){r.si.clear();r.solver=nullptr;r.inside=false;}
};
}

#include "BulletDynamics/ConstraintSolver/btInterleavedInternal.h"
#include "coupled.inc"
#include <d6order/scope.hpp>
namespace {
class NativeRollingAnisotropy : public btSequentialImpulseConstraintSolver
{
public:
    static void apply(const btCollisionObject* object,btVector3& axis)
    {
        // Upstream takes a mutable pointer but only reads the material/basis.
        // Reuse its exact float operations for direction and length-gate parity.
        applyAnisotropicFriction(const_cast<btCollisionObject*>(object),axis,
            btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION);
    }
};

void validateContact(const btTwo::Session& plan,btPersistentManifold* m0,const btContactSolverInfo& info){
    const bool allowAnisotropicPgsFriction=plan.anisotropic,
        allowAnisotropicPgsRollingFriction=plan.anisotropicRolling,
        allowTorsionalPgsFriction=plan.torsion,allowKinematicPgsContacts=plan.kinematicContacts,
        allowPgsContactMotion=plan.contactMotion;
    const int nm=1;
    auto** manifolds=&m0;
    if(!std::isfinite(double(info.m_timeStep))||info.m_timeStep<=0||
        !std::isfinite(double(info.m_erp2))||info.m_erp2<0||info.m_erp2>1||
        !std::isfinite(double(info.m_linearSlop))||info.m_linearSlop<0||
        !std::isfinite(double(info.m_sor))||info.m_sor<=0||
        !std::isfinite(double(info.m_restitutionVelocityThreshold))||info.m_restitutionVelocityThreshold<0)
        throw std::runtime_error("Contact bridge: invalid timestep or contact solver coefficients");
    auto finiteVector=[](const btVector3& v){return std::isfinite(double(v.x()))&&std::isfinite(double(v.y()))&&std::isfinite(double(v.z()));};
    auto validateBody=[&](const btCollisionObject* object){
        const auto* body=btRigidBody::upcast(object);
        if(!body||body->getLinearFactor()!=btVector3(1,1,1)||
            body->getAngularFactor()!=btVector3(1,1,1)||body->getCcdMotionThreshold()!=0||
            (!allowAnisotropicPgsFriction&&body->hasAnisotropicFriction())||
            (!allowAnisotropicPgsRollingFriction&&
                body->hasAnisotropicFriction(btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION)))
            throw std::runtime_error("Contact bridge: unsupported contact body factors, kinematic, CCD or friction");
        if(body->hasAnisotropicFriction()){
            const auto& coefficients=body->getAnisotropicFriction();
            if(!finiteVector(coefficients)||coefficients.x()<=0||coefficients.y()<=0||coefficients.z()<=0)
                throw std::runtime_error("Anisotropic contact: requires finite positive material coefficients");
        }
        if(body->hasAnisotropicFriction(btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION)){
            const auto& coefficients=body->getAnisotropicFriction();
            if(!finiteVector(coefficients)||coefficients.x()<0||coefficients.y()<0||coefficients.z()<0)
                throw std::runtime_error("Anisotropic rolling: requires finite nonnegative material coefficients");
        }
        const btScalar rolling=body->getRollingFriction(),spinning=body->getSpinningFriction();
        if((!allowTorsionalPgsFriction&&(rolling!=0||spinning!=0))||
            !std::isfinite(double(rolling))||rolling<0||!std::isfinite(double(spinning))||spinning<0)
            throw std::runtime_error("Contact bridge: torsional friction requires explicit permission and finite nonnegative coefficients");
        if(body->isKinematicObject()){
            if(!allowKinematicPgsContacts||body->getInvMass()!=0||body->getInvInertiaDiagLocal()!=btVector3(0,0,0)||
                body->getTotalForce()!=btVector3(0,0,0)||body->getTotalTorque()!=btVector3(0,0,0)||
                !finiteVector(body->getCenterOfMassPosition())||!finiteVector(body->getLinearVelocity())||!finiteVector(body->getAngularVelocity()))
                throw std::runtime_error("Contact bridge: kinematic contacts require explicit permission and finite zero-response prescribed bodies");
            for(int row=0;row<3;++row)for(int column=0;column<3;++column)
                if(body->getInvInertiaTensorWorld()[row][column]!=0||
                    !std::isfinite(double(body->getCenterOfMassTransform().getBasis()[row][column])))
                    throw std::runtime_error("Contact bridge: invalid kinematic pose or inertia");
        }
    };

    for(int i=0;i<nm;++i){
        const auto& m=*manifolds[i];validateBody(m.getBody0());validateBody(m.getBody1());
        if(m.getBody0()->isKinematicObject()||m.getBody1()->isKinematicObject()){
            const auto* other=btRigidBody::upcast(m.getBody0()->isKinematicObject()?m.getBody1():m.getBody0());
            if(!other||other->isStaticOrKinematicObject()||!std::isfinite(double(other->getInvMass()))||other->getInvMass()<=0)
                throw std::runtime_error("Contact bridge: kinematic contacts require a dynamic opposite endpoint");
        }
        for(int k=0;k<m.getNumContacts();++k){const auto& cp=m.getContactPoint(k);
            if((m.getBody0()->hasAnisotropicFriction()||m.getBody1()->hasAnisotropicFriction()||
                m.getBody0()->hasAnisotropicFriction(btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION)||
                m.getBody1()->hasAnisotropicFriction(btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION))&&
                (cp.m_contactMotion1!=0||cp.m_contactMotion2!=0))
                throw std::runtime_error("Anisotropic contact: nonzero contact motion is unsupported");
            if(!finiteVector(cp.m_normalWorldOnB)||btFabs(cp.m_normalWorldOnB.length2()-1)>btScalar(1e-3)||
                !finiteVector(cp.getPositionWorldOnA())||!finiteVector(cp.getPositionWorldOnB())||
                ((cp.m_contactPointFlags&BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED)&&
                    (!finiteVector(cp.m_lateralFrictionDir1)||!finiteVector(cp.m_lateralFrictionDir2)))||
                (cp.m_contactPointFlags&~BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED)||
                (!allowTorsionalPgsFriction&&(cp.m_combinedRollingFriction!=0||cp.m_combinedSpinningFriction!=0))||
                !std::isfinite(double(cp.m_combinedRollingFriction))||cp.m_combinedRollingFriction<0||
                !std::isfinite(double(cp.m_combinedSpinningFriction))||cp.m_combinedSpinningFriction<0||
                cp.m_frictionCFM!=0||
                !std::isfinite(double(cp.getDistance()))||!std::isfinite(double(cp.m_combinedFriction))||cp.m_combinedFriction<0||
                !std::isfinite(double(cp.m_combinedRestitution))||cp.m_combinedRestitution<0||cp.m_combinedRestitution>1)
                throw std::runtime_error("Contact bridge: custom, compliant, anchored or invalid contact unsupported");
            if(cp.m_contactMotion1!=0||cp.m_contactMotion2!=0){
                const bool twoDirections=(info.m_solverMode&SOLVER_USE_2_FRICTION_DIRECTIONS)!=0;
                if(!allowPgsContactMotion||
                    !(info.m_solverMode&SOLVER_ENABLE_FRICTION_DIRECTION_CACHING)||
                    !(cp.m_contactPointFlags&BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED)||
                    !std::isfinite(double(cp.m_contactMotion1))||!std::isfinite(double(cp.m_contactMotion2))||
                    (!twoDirections&&cp.m_contactMotion2!=0))
                    throw std::runtime_error("Contact bridge: contact motion requires permission and active cached friction directions");
                // Targets are scalar J*v values. Do not silently normalize or
                // project the application's cached axes and change their units.
                const btScalar tolerance=btScalar(1e-3);
                auto validAxis=[&](const btVector3& axis){
                    return finiteVector(axis)&&btFabs(axis.length2()-1)<=tolerance&&
                        btFabs(axis.dot(cp.m_normalWorldOnB))<=tolerance;
                };
                if(!validAxis(cp.m_lateralFrictionDir1)||
                    (twoDirections&&(!validAxis(cp.m_lateralFrictionDir2)||
                        btFabs(cp.m_lateralFrictionDir1.dot(cp.m_lateralFrictionDir2))>tolerance)))
                    throw std::runtime_error("Contact bridge: contact motion requires unit orthogonal tangent axes");
            }
            if(cp.m_combinedRollingFriction>0&&cp.getDistance()<=m.getContactProcessingThreshold()){
                // Spin is always generated here, even with coefficient zero.
                // Rolling axes are transformed and may be omitted by native's
                // length gate. Validate only the rows it will actually divide by.
                btVector3 axes[3];axes[0]=cp.m_normalWorldOnB;
                btPlaneSpace1(axes[0],axes[1],axes[2]);axes[1].normalize();axes[2].normalize();
                auto validateResponse=[&](const btVector3& axis){
                    if(!finiteVector(axis))
                        throw std::runtime_error("Anisotropic rolling: nonfinite angular direction");
                    btScalar response=0;
                    for(const auto* object:{m.getBody0(),m.getBody1()}){
                        const auto* body=btRigidBody::upcast(object);
                        if(body->getInvMass()!=0||body->isKinematicObject())
                            response+=axis.dot(body->getInvInertiaTensorWorld()*axis);
                    }
                    if(!std::isfinite(double(response))||response<=0||
                        !std::isfinite(double(btScalar(1)/response))||btScalar(1)/response<=0)
                        throw std::runtime_error("Contact bridge: torsional friction requires finite positive angular response");
                };
                validateResponse(axes[0]);
                const bool anisotropic=m.getBody0()->hasAnisotropicFriction(btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION)||
                    m.getBody1()->hasAnisotropicFriction(btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION);
                for(int a=1;a<3;++a){
                    if(anisotropic){
                        NativeRollingAnisotropy::apply(m.getBody0(),axes[a]);
                        NativeRollingAnisotropy::apply(m.getBody1(),axes[a]);
                        if(!finiteVector(axes[a]))
                            throw std::runtime_error("Anisotropic rolling: nonfinite transformed direction");
                        // Do not round the double literal to btScalar: native
                        // compares its float length against exactly this literal.
                        if(!(axes[a].length()>0.001))continue;
                    }
                    validateResponse(axes[a]);
                }
            }
        }
    }
}
// The real islands are available only after collision detection. Kinematic
// and static anchors can be shared without joining the dynamic components.
void checkContactGroups(btPhysXTgsDynamicsWorld& world, btTwo::Session& plan,
                        const btContactSolverInfo& info){
    auto* dispatcher=world.getDispatcher();
    std::unordered_set<int> shared;
    plan.contactPairs.clear();
    for(int i=0;i<world.getNumConstraints();++i){
        auto* c=world.getConstraint(i);
        if(!c->isEnabled() || c->isPhysXBroken() || !plan.owners.count(c))continue;
        for(auto* b:{&c->getRigidBodyA(),&c->getRigidBodyB()})
            if(!b->isStaticOrKinematicObject() && b->getIslandTag()>=0)
                shared.insert(b->getIslandTag());
    }
    auto relevant=[&](const btCollisionObject* b){
        return !b->isStaticOrKinematicObject() && shared.count(b->getIslandTag());
    };
    for(int i=0;i<world.getNumConstraints();++i){
        auto* c=world.getConstraint(i);
        if(!c->isEnabled() || c->isPhysXBroken() ||
           (!relevant(&c->getRigidBodyA()) && !relevant(&c->getRigidBodyB())))continue;
        if(c->getOverrideNumSolverIterations()>0)
            btHook::fail("per-joint budget in paired island");
    }
    for(int i=0;i<dispatcher->getNumManifolds();++i){
        auto* m=dispatcher->getManifoldByIndexInternal(i);
        const auto* a=m->getBody0();const auto* b=m->getBody1();
        if(!relevant(a) && !relevant(b))continue;
        if(!a->hasContactResponse() || !b->hasContactResponse() || !dispatcher->needsResponse(a,b))continue;
        bool active=false;
        for(int j=0;j<m->getNumContacts();++j){
            auto d=m->getContactPoint(j).getDistance();
            if(!std::isfinite(d) || d<=m->getContactProcessingThreshold())active=true;
        }
        if(!active)continue;
        if(!plan.contacts || plan.warm || info.m_globalCfm!=0 || info.m_frictionCFM!=0)
            btHook::fail("cold rigid contact permission required");
        try{validateContact(plan,m,info);}
        catch(const std::runtime_error&){btHook::fail("incompatible rigid contact or missing permission");}
        plan.contactPairs.insert(m);
    }
}

}
class btPhysXTgsBulletSolver : public btSequentialImpulseConstraintSolver
{
    btPhysXContactRouting& m_contacts;
    const btPhysXTgsStep& m_tgsStep;
    btBackendDetail::PreparedSweeps m_preparedSweeps;

    void convertContacts(btPersistentManifold** manifolds, int count, const btContactSolverInfo& info) override
    {
        if (m_contacts.hasRequests() || m_contacts.m_cpu.enabled())
        {
            btAlignedObjectArray<btPersistentManifold*> bulletManifolds;
            m_contacts.prepareManifolds(manifolds, count, m_tmpSolverBodyPool, m_tgsStep, bulletManifolds);
            btSequentialImpulseConstraintSolver::convertContacts(bulletManifolds.size() ? &bulletManifolds[0] : 0,
                bulletManifolds.size(), info);
        }
        else
            btSequentialImpulseConstraintSolver::convertContacts(manifolds, count, info);
    }

public:
    btPhysXTgsBulletSolver(btPhysXContactRouting& contacts, const btPhysXTgsStep& step)
        : m_contacts(contacts), m_tgsStep(step) {}

    void begin(btAlignedObjectArray<btCollisionObject*>& bodies,
        btAlignedObjectArray<btPersistentManifold*>& manifolds,
        btAlignedObjectArray<btTypedConstraint*>& constraints,
        const btContactSolverInfo& info, btIDebugDraw* debug)
    {
        solveGroupCacheFriendlySetup(bodies.size() ? &bodies[0] : 0,
            bodies.size(), manifolds.size() ? &manifolds[0] : 0,
            manifolds.size(), constraints.size() ? &constraints[0] : 0,
            constraints.size(), info, debug);
        solveGroupCacheFriendlySplitImpulseIterations(
            bodies.size() ? &bodies[0] : 0, bodies.size(),
            manifolds.size() ? &manifolds[0] : 0, manifolds.size(),
            constraints.size() ? &constraints[0] : 0, constraints.size(),
            info, debug);
    }
    void iteratePlain(int iteration, btAlignedObjectArray<btCollisionObject*>& bodies,
        btAlignedObjectArray<btPersistentManifold*>& manifolds,
        btAlignedObjectArray<btTypedConstraint*>& constraints,
        const btContactSolverInfo& info, btIDebugDraw* debug)
    {
        solveSingleIteration(iteration, bodies.size() ? &bodies[0] : 0,
            bodies.size(), manifolds.size() ? &manifolds[0] : 0,
            manifolds.size(), constraints.size() ? &constraints[0] : 0,
            constraints.size(), info, debug);
    }
    void iterate(int iteration, btAlignedObjectArray<btCollisionObject*>& bodies,
        btAlignedObjectArray<btPersistentManifold*>& manifolds,
        btAlignedObjectArray<btTypedConstraint*>& constraints,
        const btContactSolverInfo& info, btIDebugDraw* debug)
    {
        if (!iteration) m_preparedSweeps.bind(m_tmpSolverNonContactConstraintPool,constraints.size()?&constraints[0]:nullptr,constraints.size());
        m_preparedSweeps.begin(iteration,true,(btModeOne::group && btModeOne::group->single) ||
            m_tgsStep.isPositionIteration(iteration));
        btRowDetail::Scope current(static_cast<btSequentialImpulseConstraintSolver*>(this),m_preparedSweeps.index());
        solveSingleIteration(iteration, bodies.size() ? &bodies[0] : 0,
            bodies.size(), manifolds.size() ? &manifolds[0] : 0,
            manifolds.size(), constraints.size() ? &constraints[0] : 0,
            constraints.size(), info, debug);
        m_preparedSweeps.finish(iteration);
    }
    int iterationCount(const btContactSolverInfo& info) const
    {
        return btMax(info.m_numIterations, m_maxOverrideNumSolverIterations);
    }
    void notifyPrepared(const btContactSolverInfo& info)
    {
        if (btHook::Run* run=btHook::forSolver(this))
            btHook::siBegin(*run,m_tmpSolverBodyPool,m_tmpSolverNonContactConstraintPool,info,
                getActiveConstraintRowSolverGeneric()==getScalarConstraintRowSolverGeneric());
    }
    btModeOne::Rows& normals(){return m_tmpSolverContactConstraintPool;}
    btModeOne::Rows& sliding(){return m_tmpSolverContactFrictionConstraintPool;}
    btModeOne::Rows& rolling(){return m_tmpSolverContactRollingFrictionConstraintPool;}
    btModeOne::Rows& jointPool(){return m_tmpSolverNonContactConstraintPool;}
    btModeOne::Slots slots;
    bool scalarRows(){return getActiveConstraintRowSolverGeneric()==getScalarConstraintRowSolverGeneric();}
    int jointRowCount() const { return m_tmpSolverNonContactConstraintPool.size(); }
    int contactRowCount() const { return m_tmpSolverContactConstraintPool.size(); }
    btAlignedObjectArray<btSolverBody>& pool() { return m_tmpSolverBodyPool; }
    void solveTgsContacts() { m_contacts.solveIteration(m_tmpSolverBodyPool); }
    void advanceTgsContacts() { m_contacts.advance(m_tmpSolverBodyPool); }
    void publishVelocities()
    {
        for (int i = 0; i < m_tmpSolverBodyPool.size(); ++i)
        {
            btSolverBody& s = m_tmpSolverBodyPool[i];
            if (!s.m_originalBody) continue;
            s.m_originalBody->setLinearVelocity(s.m_linearVelocity +
                s.m_externalForceImpulse + s.m_deltaLinearVelocity);
            s.m_originalBody->setAngularVelocity(s.m_angularVelocity +
                s.m_externalTorqueImpulse + s.m_deltaAngularVelocity);
        }
    }
    void importVelocitiesAndTransforms()
    {
        for (int i = 0; i < m_tmpSolverBodyPool.size(); ++i)
        {
            btSolverBody& s = m_tmpSolverBodyPool[i];
            if (!s.m_originalBody) continue;
            s.m_deltaLinearVelocity = s.m_originalBody->getLinearVelocity() -
                s.m_linearVelocity - s.m_externalForceImpulse;
            s.m_deltaAngularVelocity = s.m_originalBody->getAngularVelocity() -
                s.m_angularVelocity - s.m_externalTorqueImpulse;
            s.m_worldTransform = s.m_originalBody->getWorldTransform();
        }
    }
    void finish(btAlignedObjectArray<btCollisionObject*>& bodies,
        const btContactSolverInfo& info)
    {
        if (btHook::Run* run=btHook::forSolver(this)) btHook::siFinish(*run);
        solveGroupCacheFriendlyFinish(bodies.size() ? &bodies[0] : 0,
            bodies.size(), info);
    }
};

namespace
{
// DyTGSDynamics.cpp stores angular velocity in the square-root inertia basis.
// Keep that value across iterations. Import only changes from another solver.
struct NativeBodyState
{
    physx::PxVec3 position, linear, angular, deltaLinear, deltaAngular, publishedAngular;
    physx::PxVec3 linearMask, angularMask;
    physx::PxQuat initialRotation, deltaRotation;
    physx::PxMat33 sqrtInverseInertia, sqrtInertia;
    float inverseMass;

    void initialize(const btRigidBody& body, bool dynamic)
    {
        using namespace physx;
        using namespace btPhysXTgsNativeMath;
        position = vector(body.getCenterOfMassPosition());
        initialRotation = rotation(body.getCenterOfMassRotation());
        deltaRotation = PxQuat(PxIdentity);
        deltaLinear = deltaAngular = PxVec3(0.f);
        inverseMass = dynamic && body.getInvMass() > 0 ? 1.f / float(body.getMass()) : 0.f;
        linearMask = vector(btPhysXTgsAxisMask(body.getLinearFactor()));
        angularMask = vector(btPhysXTgsAxisMask(body.getAngularFactor()));
        PxVec3 inverseRoot(0.f), root(0.f);
        if (dynamic)
        {
            const btVector3 inertia = body.getLocalInertia();
            for (int i = 0; i < 3; ++i)
            {
                const float value = float(inertia[i]);
                if (value > 0.f)
                {
                    inverseRoot[i] = PxSqrt(1.f / value);
                    root[i] = 1.f / inverseRoot[i];
                }
            }
        }
        const PxMat33Padded basis(initialRotation);
        Cm::transformInertiaTensor(inverseRoot, basis, sqrtInverseInertia);
        Cm::transformInertiaTensor(root, basis, sqrtInertia);
        linear = dynamic ? vector(body.getLinearVelocity()).multiply(linearMask) : PxVec3(0.f);
        publishedAngular = dynamic ? vector(body.getAngularVelocity()).multiply(angularMask) : PxVec3(0.f);
        angular = sqrtInertia * publishedAngular;
    }

    void importVelocity(const btRigidBody& body)
    {
        using btPhysXTgsNativeMath::vector;
        linear = vector(body.getLinearVelocity()).multiply(linearMask);
        const physx::PxVec3 velocity = vector(body.getAngularVelocity()).multiply(angularMask);
        angular += sqrtInertia * (velocity - publishedAngular);
        publishedAngular = velocity;
    }

    void publishVelocity(btRigidBody& body)
    {
        using btPhysXTgsNativeMath::vector;
        publishedAngular = (sqrtInverseInertia * angular).multiply(angularMask);
        body.setLinearVelocity(vector(linear));
        body.setAngularVelocity(vector(publishedAngular));
    }

    void advance(btRigidBody& body, float dt)
    {
        using namespace physx;
        using namespace btPhysXTgsNativeMath;
        linear = linear.multiply(linearMask);
        const PxVec3 displacement = linear * dt;
        position += displacement;
        deltaLinear += displacement;
        const PxVec3 omega = (sqrtInverseInertia * angular).multiply(angularMask);
        const float speedSquared = omega.magnitudeSquared();
        if (speedSquared > 0.f)
        {
            const float speed = PxSqrt(speedSquared);
            float sine, cosine;
            PxSinCos(dt * speed * .5f, sine, cosine);
            const PxVec3 imaginary = omega * (sine / speed);
            const PxQuat derivative(imaginary.x, imaginary.y, imaginary.z, 0.f);
            deltaRotation = (derivative * deltaRotation + deltaRotation * cosine).getNormalized();
        }
        deltaAngular += angular * dt;
        publishVelocity(body);
        body.setCenterOfMassPose(vector(position), rotation((deltaRotation * initialRotation).getNormalized()));
    }
};

struct BodyState
{
    BT_DECLARE_ALIGNED_ALLOCATOR();
    btRigidBody* body;
    btTransform initial;
    btMatrix3x3 inverseInertia;
    btVector3 linearMask, angularMask;
    btVector3 deltaLinear, deltaAngular;
    btVector3 initialLinear, initialAngular, savedForce, savedTorque;
    struct Retained {
        btVector3 linear{0,0,0},angular{0,0,0};
        physx::PxVec3 nativeV{0.f},nativeW{0.f};
    };
    Retained* retained=nullptr;
    NativeBodyState native;
    bool loadsHeld=false;
    int savedFlags;
    bool tgsOwned;
    BodyState() : body(0), deltaLinear(0,0,0), deltaAngular(0,0,0),savedFlags(0),tgsOwned(false) {}
};
struct PreparedRow : btPhysXTgsRowConstants
{
    // Lifetime: the owning typed constraint's latched substep.
    btPrepared1D* projection = nullptr;
    BT_DECLARE_ALIGNED_ALLOCATOR();
    btPhysXTgs1DRow source;
    btTypedConstraint* owner;
    int index, bodyA, bodyB;
    bool disablePreprocessing;
    btScalar minResponseThreshold;
    btVector3 initialRA, initialRB;
    btVector3 angularOffsetA, angularOffsetB;
    btScalar linearScaleA, linearScaleB, angularScaleA, angularScaleB;
    btScalar impulse;
    PreparedRow() : owner(0), index(-1), bodyA(-1), bodyB(-1),
        linearScaleA(1),linearScaleB(1),angularScaleA(1),angularScaleB(1),
        disablePreprocessing(false),minResponseThreshold(0),impulse(0) {}
};
int findBody(btAlignedObjectArray<BodyState>& bodies, btRigidBody* body)
{
    for(int i=0;i<bodies.size();++i)if(bodies[i].body==body)return i;
    const btPhysXTgsRigidBodyState initial = btPhysXTgsReadRigidBody(*body);
    BodyState state;state.body=body;state.initial=initial.m_pose;
    state.inverseInertia=body->getInvInertiaTensorWorld();
    state.linearMask = initial.m_linearMask;
    state.angularMask = initial.m_angularMask;
    if (state.angularMask != btVector3(1, 1, 1))
    {
        state.inverseInertia = state.inverseInertia.scaled(state.angularMask);
        for (int axis = 0; axis < 3; ++axis) state.inverseInertia[axis] *= state.angularMask[axis];
    }
    state.initialLinear=initial.m_linearVelocity;state.initialAngular=initial.m_angularVelocity;
    bodies.push_back(state);return bodies.size()-1;
}
bool isDynamic(const BodyState& s)
{return btPhysXTgsClassifyRigidBody(*s.body) == BT_PHYSX_TGS_DYNAMIC;}

// Retain TGS responses as the actual row increments (not final J times
// the accumulated impulse). In the native path angular deltas still use
// the square-root inertia basis until this boundary.
void enterVelocity(btTwo::Session& plan,btPhysXTgsBulletSolver& bullet,
                   btAlignedObjectArray<BodyState>& bodies,bool useNative){
    auto& pool=bullet.pool();
    auto& joints=bullet.jointPool();
    const auto& slots=bullet.slots;
    if(slots.size()!=size_t(joints.size()))btHook::fail("interleaved SI row count changed");
    btTwo::record(plan,pool,3);
    btModeOne::conclude(joints,slots);
    if(plan.restart){
        // Rebuild D6 and controlled contact endpoints. A different component may have a valid
        // velocity even when its SI delta is not exactly representable.
        btAlignedObjectArray<btSolverBody> staged=pool;
        std::vector<unsigned char> touched(pool.size(),0);
        if(plan.contacts){
            auto& normals=bullet.normals();
            if(plan.controlled.size()!=size_t(normals.size()) || plan.normalVelocity.size()!=plan.controlled.size())
                btHook::fail("interleaved contact layout changed");
            for(int i=0;i<normals.size();++i)if(plan.controlled[i]){
                auto& row=normals[i];
                touched[row.m_solverBodyIdA]=touched[row.m_solverBodyIdB]=1;
                row.m_rhs=plan.normalVelocity[i];
                row.m_appliedImpulse=0;
            }
            for(auto* rows:{&bullet.sliding(),&bullet.rolling()})
                for(int i=0;i<rows->size();++i){
                    auto& row=(*rows)[i];
                    if(plan.controlled[row.m_frictionIndex])row.m_appliedImpulse=0;
                }
        }
        for(int i=0;i<joints.size();++i)if(slots[i]){
            touched[joints[i].m_solverBodyIdA]=1;
            touched[joints[i].m_solverBodyIdB]=1;
        }
        for(int i=0;i<pool.size();++i){
            staged[i].internalGetDeltaLinearVelocity().setZero();
            staged[i].internalGetDeltaAngularVelocity().setZero();
        }
        for(int i=0;i<bodies.size();++i){
            auto& state=bodies[i];
            if(!isDynamic(state) || !state.body->isActive())continue;
            int id=state.body->getCompanionId();
            if(id<0 || id>=pool.size() || pool[id].m_originalBody!=state.body)
                btHook::fail("missing active interleaved solver body");
            if(!touched[id] || !state.tgsOwned)continue;
            auto& body=staged[id];
            if(useNative){
                using btPhysXTgsNativeMath::vector;
                body.internalGetDeltaLinearVelocity()=vector(state.retained->nativeV);
                body.internalGetDeltaAngularVelocity()=vector((state.native.sqrtInverseInertia*
                    state.retained->nativeW).multiply(state.native.angularMask));
            }else{
                body.internalGetDeltaLinearVelocity()=state.retained->linear;
                body.internalGetDeltaAngularVelocity()=state.retained->angular;
            }
        }
        const bool scalar=bullet.scalarRows();
        btModeOne::replayNative(joints,staged,slots,scalar);
        btTwo::record(plan,staged,4);
        if(plan.warm)btModeOne::velocitySeeds(&plan,joints,staged,slots,scalar);
        for(int i=0;i<pool.size();++i)if(touched[i] && pool[i].m_originalBody){
            auto& s=staged[i];
            if(!btConstraintVectorFinite(s.m_linearVelocity+s.m_externalForceImpulse+s.m_deltaLinearVelocity) ||
               !btConstraintVectorFinite(s.m_angularVelocity+s.m_externalTorqueImpulse+s.m_deltaAngularVelocity))
                btHook::fail("nonfinite rebuilt velocity");
            pool[i].internalGetDeltaLinearVelocity()=s.m_deltaLinearVelocity;
            pool[i].internalGetDeltaAngularVelocity()=s.m_deltaAngularVelocity;
        }
        if(useNative)for(int i=0;i<bodies.size();++i){
            auto& x=bodies[i];
            if(!x.tgsOwned || !isDynamic(x) || !x.body->isActive())continue;
            int id=x.body->getCompanionId();
            if(!touched[id])continue;
            // Import the next published velocity absolutely. Keep integrated
            // pose, elapsed time, TGS totals and the displacement accumulators.
            x.native.publishedAngular=physx::PxVec3(0.f);
            x.native.angular=physx::PxVec3(0.f);
        }
    }
    for(int i=0;i<joints.size();++i)if(slots[i])
        plan.history.at(slots[i]).velocity=btScalar(joints[i].m_appliedImpulse);
    if(!plan.restart)btTwo::record(plan,pool,4);
    btTwo::record(plan,pool,5);
}
physx::PxVec3 prepareNativeVelocity(const btVector3& initial, const btVector3& acceleration,
    btScalar damping, btScalar limit, float dt)
{
    using namespace physx;
    using btPhysXTgsNativeMath::vector;
    PxVec3 velocity = vector(initial) + vector(acceleration) * dt;
    velocity *= PxMax(0.f, 1.f - float(damping) * dt);
    const float magnitudeSquared = velocity.magnitudeSquared();
    const float limitSquared = float(limit) * float(limit);
    if (magnitudeSquared > limitSquared)
        velocity *= PxSqrt(limitSquared / magnitudeSquared);
    return velocity;
}
btScalar projectedVelocity(const BodyState& s,const btVector3& lin,const btVector3& ang)
{return s.body->isKinematicObject()?btScalar(0):lin.dot(s.body->getLinearVelocity())+ang.dot(s.body->getAngularVelocity());}
btScalar response(const BodyState& a,const BodyState& b,const PreparedRow& row,
    const btVector3& la,const btVector3& aa,const btVector3& lb,const btVector3& ab)
{
    btScalar result=0;
    if(isDynamic(a))result+=a.body->getInvMass()*row.linearScaleA*(la*a.linearMask).length2()+
        row.angularScaleA*aa.dot(a.inverseInertia*aa);
    if(isDynamic(b))result+=b.body->getInvMass()*row.linearScaleB*(lb*b.linearMask).length2()+
        row.angularScaleB*ab.dot(b.inverseInertia*ab);
    return result;
}
void apply(BodyState& s,const btVector3& lin,const btVector3& ang,
    btScalar linearScale,btScalar angularScale,btScalar impulse)
{
    if(!isDynamic(s)||!s.body->isActive()||impulse==0)return;
    if(s.retained){
        s.retained->linear+=(lin*s.linearMask)*(impulse*s.body->getInvMass()*linearScale);
        s.retained->angular+=(s.inverseInertia*ang)*(impulse*angularScale);
    }
    s.body->setLinearVelocity(s.body->getLinearVelocity()+
        (lin*s.linearMask)*(impulse*s.body->getInvMass()*linearScale));
    s.body->setAngularVelocity(s.body->getAngularVelocity()+
        (s.inverseInertia*ang)*(impulse*angularScale));
}
btScalar massDot(const PreparedRow& lhs,const PreparedRow& rhs,
    const btAlignedObjectArray<BodyState>& bodies)
{
    const BodyState& a=bodies[lhs.bodyA];const BodyState& b=bodies[lhs.bodyB];
    const btPhysXTgs1DRow& l=lhs.source;const btPhysXTgs1DRow& r=rhs.source;
    btScalar result=0;
    if(isDynamic(a))result+=a.body->getInvMass()*lhs.linearScaleA*l.m_linearA.dot(r.m_linearA*a.linearMask)+
        lhs.angularScaleA*l.m_angularA.dot(a.inverseInertia*r.m_angularA);
    if(isDynamic(b))result+=b.body->getInvMass()*lhs.linearScaleB*l.m_linearB.dot(r.m_linearB*b.linearMask)+
        lhs.angularScaleB*l.m_angularB.dot(b.inverseInertia*r.m_angularB);
    return result;
}
// DyConstraintSetup.cpp uses up to five quaternion Jacobi rotations, then
// rotates the three Jacobians, their errors and their target velocities.
void diagonalizeSlerp(PreparedRow* rows, const btAlignedObjectArray<BodyState>& bodies)
{
    btMatrix3x3 mass;
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)mass[i][j]=massDot(rows[i],rows[j],bodies);
    btQuaternion rotation=btQuaternion::getIdentity();
    for(int i=0;i<5;++i)
    {
        const btMatrix3x3 axes(rotation);
        const btMatrix3x3 d=axes.transpose()*mass*axes;
        const btScalar x=btFabs(d[1][2]),y=btFabs(d[0][2]),z=btFabs(d[0][1]);
        const int axis=x>y&&x>z ? 0 : y>z ? 1 : 2;
        const int j=(axis+1)%3,k=(axis+2)%3;
        const btScalar off=2*d[j][k],difference=d[j][j]-d[k][k];
        if(off==0 || btFabs(difference)>btScalar(2e6)*btFabs(off)) break;
        const btScalar w=difference/off;
        btQuaternion next(0,0,0,1);
        if(btFabs(w)>1000) next[axis]=1/(4*w);
        else
        {
            const btScalar t=1/(btFabs(w)+btSqrt(w*w+1));
            const btScalar cosine=1/btSqrt(t*t+1);
            next[axis]=btSqrt((1-cosine)/2)*(w<0?-1:1);
            next[3]=btSqrt((1+cosine)/2);
        }
        rotation=(rotation*next).normalized();
    }
    const btMatrix3x3 axes(rotation);
    const btPhysXTgs1DRow original[]={rows[0].source,rows[1].source,rows[2].source};
    for(int i=0;i<3;++i)
    {
        auto& row=rows[i].source;
        row.m_linearA.setZero();row.m_angularA.setZero();
        row.m_linearB.setZero();row.m_angularB.setZero();
        row.m_geometricError=row.m_velocityTarget=0;
        for(int j=0;j<3;++j)
        {
            const btScalar weight=axes[j][i];
            row.m_linearA+=weight*original[j].m_linearA;
            row.m_angularA+=weight*original[j].m_angularA;
            row.m_linearB+=weight*original[j].m_linearB;
            row.m_angularB+=weight*original[j].m_angularB;
            row.m_geometricError+=weight*original[j].m_geometricError;
            row.m_velocityTarget+=weight*original[j].m_velocityTarget;
        }
    }
}

void preprocessRows(btAlignedObjectArray<PreparedRow>& rows,int first,
    const btAlignedObjectArray<BodyState>& bodies)
{
    // DyConstraintSetup.cpp preprocessRows/orthogonalize: drives (eNONE)
    // retain their Jacobians; equalities form a mass-metric basis separately
    // for rotational and linear rows; inequalities project only onto that basis.
    for(int i=first;i<rows.size();++i)
    {
        if(i+2<rows.size() && !rows[i].disablePreprocessing &&
            rows[i].source.m_solveHint==BT_TGS_HINT_SLERP_SPRING &&
            rows[i+1].source.m_solveHint==BT_TGS_HINT_SLERP_SPRING &&
            rows[i+2].source.m_solveHint==BT_TGS_HINT_SLERP_SPRING &&
            rows[i].source.m_improvedSlerp)
        {
            diagonalizeSlerp(&rows[i],bodies);
            diagonalizeSlerp(&rows[i],bodies);
            i+=2;
            continue;
        }
        const int key=btPhysXTgsRowKey(rows[i].source);
        if(rows[i].disablePreprocessing || (key!=1024&&key!=1025&&key!=2048&&key!=2049))continue;
        for(int j=first;j<i;++j)
        {
            if(btPhysXTgsRowKey(rows[j].source)!=(key&~1))
                continue;
            const btScalar denominator=massDot(rows[j],rows[j],bodies);
            if(denominator<=0)continue;
            const btScalar projection=massDot(rows[i],rows[j],bodies)/denominator;
            btPhysXTgs1DRow& current=rows[i].source;
            const btPhysXTgs1DRow& basis=rows[j].source;
            current.m_linearA-=projection*basis.m_linearA;
            current.m_angularA-=projection*basis.m_angularA;
            current.m_linearB-=projection*basis.m_linearB;
            current.m_angularB-=projection*basis.m_angularB;
            current.m_geometricError-=projection*basis.m_geometricError;
            current.m_velocityTarget-=projection*basis.m_velocityTarget;
        }
    }
}
void sortRows(btAlignedObjectArray<PreparedRow>& rows,int first)
{
    for(int i=first+1;i<rows.size();++i)
    {
        PreparedRow value=rows[i];int j=i;
        while(j>first&&btPhysXTgsRowKey(value.source)<btPhysXTgsRowKey(rows[j-1].source))
        {rows[j]=rows[j-1];--j;}
        rows[j]=value;
    }
}
bool prepareRow(PreparedRow& r,const btAlignedObjectArray<BodyState>& bodies,
    btScalar dt,btScalar h,btScalar lengthScale,btScalar erp,bool nativeFloatArithmetic)
{
    btPhysXTgs1DRow& s=r.source;
    const BodyState& a=bodies[r.bodyA];const BodyState& b=bodies[r.bodyB];
    const btScalar unit=response(a,b,r,s.m_linearA,s.m_angularA,s.m_linearB,s.m_angularB);
    if(!btConstraintScalarFinite(unit)||unit<0)return false;
    const btScalar dynamicSpeed=projectedVelocity(a,s.m_linearA,s.m_angularA)+projectedVelocity(b,s.m_linearB,s.m_angularB);
    const btScalar kinematicSpeed=(a.body->isKinematicObject()?s.m_linearA.dot(a.body->getLinearVelocity())+s.m_angularA.dot(a.body->getAngularVelocity()):btScalar(0))+
        (b.body->isKinematicObject()?s.m_linearB.dot(b.body->getLinearVelocity())+s.m_angularB.dot(b.body->getAngularVelocity()):btScalar(0));
    if(!btPreparePhysXTgsConstants(r, s, dt, h, lengthScale, erp, unit,
        r.minResponseThreshold, dynamicSpeed, kinematicSpeed, false, nativeFloatArithmetic)) return false;
    if(auto* p=r.projection)
    {
        // The non-island path prepares again after predicting forces. Publish
        // the last successful setup, including its actual local position dt.
        p->dt=dt; p->h=h; p->response=unit;
        p->initialSpeed=dynamicSpeed; p->kinematicSpeed=kinematicSpeed;
        p->targetVelocity=r.targetVelocity; p->initialBias=r.initialBias;
        p->biasScale=r.biasScale; p->maxBias=r.maxBias; p->velocityMultiplier=r.velocityMultiplier;
        p->lower=nativeFloatArithmetic?btScalar(float(s.m_minImpulse)):s.m_minImpulse;
        p->upper=nativeFloatArithmetic?btScalar(float(s.m_maxImpulse)):s.m_maxImpulse;
        p->inverseDiagonal=unit>0?btScalar(1)/unit:btScalar(0);
        p->cfm=0;
        // Equivalent constants at t=0, not a prediction of later geometry.
        const btScalar scale=s.m_spring?btScalar(1):p->inverseDiagonal;
        const btScalar bias=btClamped(r.initialBias,(s.m_solveHint&1)?-SIMD_INFINITY:-r.maxBias,r.maxBias);
        p->positionRhs=(bias+r.targetVelocity)*scale;
        p->velocityRhs=s.m_spring?btScalar(0):(s.m_keepBias?p->positionRhs:r.targetVelocity*scale);
        p->positionCount=p->velocityCount=0;
        p->lastPositionRhs=p->lastVelocityRhs=0;
        p->positionImpulse=p->velocityImpulse=0;
        p->ready=true;
    }
    return true;
}

// Scoped access to a rigid 1D row. Inspect and seed run the same lever-arm
// reconstruction and projection as the actual solver. Neither advances time,
// records a residual, nor performs an extra unconstrained velocity update.
enum TgsOperation { TgsInspect, TgsSeed, TgsCustom };
struct TgsVisit
{
    btHook::Batch& batch;
    int slot;
    TgsOperation op;

    void sample(const PreparedRow& r, const BodyState& a, const BodyState& b,
                const btVector3& angA, const btVector3& angB, bool native,
                btScalar unit, btScalar rhs, btScalar multiplier, bool skip) const
    {
        auto& v=batch.rows[slot].row;
        v.linear[0]=r.source.m_linearA;
        v.linear[1]=r.source.m_linearB;
        v.angular[0]=angA;
        v.angular[1]=angB;
        const BodyState* ends[2]={&a,&b};
        for (int k=0;k<2;++k)
        {
            const BodyState& s=*ends[k];
            if (native && isDynamic(s))
            {
                using btPhysXTgsNativeMath::vector;
                v.velocity[k]=vector(s.native.linear);
                v.spin[k]=vector((s.native.sqrtInverseInertia*s.native.angular).multiply(s.native.angularMask));
            }
            else
            {
                v.velocity[k]=s.body->getLinearVelocity();
                v.spin[k]=s.body->getAngularVelocity();
            }
        }
        v.impulse=r.impulse;
        // Native kernels clamp with FP32 bounds, even in a double build.
        v.lower=native ? btScalar(float(r.source.m_minImpulse)) : r.source.m_minImpulse;
        v.upper=native ? btScalar(float(r.source.m_maxImpulse)) : r.source.m_maxImpulse;
        v.diagonal=unit>0 ? btScalar(1)/unit : 0;
        v.rhs=skip ? 0 : rhs;
        v.velocityMultiplier=skip ? 0 : multiplier;
        v.cfm=0;
    }

    btScalar requested(btScalar unit) const
    {
        if (!(unit>0) || !btConstraintScalarFinite(unit))
            btHook::fail("no finite TGS response");
        // Both entry points check for finite, bounded and representable
        // totals, then round to the selected backend before returning.
        return op==TgsSeed ? batch.rows[slot].seed : batch.kernel(slot);
    }
};

void solveNativeRow(PreparedRow& row, const btAlignedObjectArray<PreparedRow>& rows,
    btAlignedObjectArray<BodyState>& bodies, float elapsed, bool positionIteration, const TgsVisit* hook=nullptr)
{
    using namespace physx;
    using namespace aos;
    using btPhysXTgsNativeMath::vector;
    BodyState& a = bodies[row.bodyA];
    BodyState& b = bodies[row.bodyB];
    const bool activeA = isDynamic(a) && a.body->isActive();
    const bool activeB = isDynamic(b) && b.body->isActive();
    const bool skip=(!activeA && !activeB) || (row.source.m_spring && !positionIteration);
    if (skip && (!hook || hook->op!=TgsInspect))
    {
        if (hook && hook->op==TgsSeed) btHook::fail("inactive native TGS seed");
        return;
    }

    const NativeBodyState& x = a.native;
    const NativeBodyState& y = b.native;
    const btPhysXTgs1DRow& source = row.source;
    const Vec3V initialA = V3LoadU(vector(row.initialRA));
    const Vec3V initialB = V3LoadU(vector(row.initialRB));
    const Vec3V ra = QuatRotate(QuatVLoadU(&x.deltaRotation.x), initialA);
    const Vec3V rb = QuatRotate(QuatVLoadU(&y.deltaRotation.x), initialB);
    const Vec3V linearA = V3LoadU(vector(source.m_linearA));
    const Vec3V linearB = V3LoadU(vector(source.m_linearB));
    const Vec3V projectedLinearA = V3Mul(linearA, V3LoadU(x.linearMask));
    const Vec3V projectedLinearB = V3Mul(linearB, V3LoadU(y.linearMask));
    const Vec3V angularMaskA = V3LoadU(x.angularMask), angularMaskB = V3LoadU(y.angularMask);
    const PxMat33& mA = x.sqrtInverseInertia;
    const PxMat33& mB = y.sqrtInverseInertia;
    const Mat33V invA(V3LoadU(mA.column0), V3LoadU(mA.column1), V3LoadU(mA.column2));
    const Mat33V invB(V3LoadU(mB.column0), V3LoadU(mB.column1), V3LoadU(mB.column2));
    Vec3V worldA,worldB;
    FloatV extraMotion=FZero();
    if(const auto* p=row.projection)
    {
        const Vec3V da=V3LoadU(vector(p->correction[0])), db=V3LoadU(vector(p->correction[1]));
        const Vec3V qa=V3LoadU(vector(p->locked[0])), qb=V3LoadU(vector(p->locked[1]));
        const Vec3V ca=V3Sub(QuatRotate(QuatVLoadU(&x.deltaRotation.x),da),da);
        const Vec3V cb=V3Sub(QuatRotate(QuatVLoadU(&y.deltaRotation.x),db),db);
        worldA=V3Add(V3LoadU(vector(source.m_angularA)),V3Add(V3Cross(V3Sub(ra,initialA),linearA),V3Cross(ca,qa)));
        worldB=V3Add(V3LoadU(vector(source.m_angularB)),V3Add(V3Cross(V3Sub(rb,initialB),linearB),V3Cross(cb,qb)));
        if(positionIteration || source.m_keepBias)
        {
            // Native deltaAngular is integrated in inertia-normalized space.
            const Vec3V ka=M33MulV3(invA,V3Mul(angularMaskA,V3LoadU(vector(p->spin[0]))));
            const Vec3V kb=M33MulV3(invB,V3Mul(angularMaskB,V3LoadU(vector(p->spin[1]))));
            extraMotion=FAdd(FAdd(V3Dot(ca,qa),V3Dot(cb,qb)),
                             FAdd(V3Dot(ka,V3LoadU(x.deltaAngular)),V3Dot(kb,V3LoadU(y.deltaAngular))));
        }
    }
    else
    {
        worldA=V3Add(V3LoadU(vector(row.angularOffsetA)),V3Cross(ra,linearA));
        worldB=V3Add(V3LoadU(vector(row.angularOffsetB)),V3Cross(rb,linearB));
    }
    Vec3V angularA = M33MulV3(invA,V3Mul(angularMaskA,worldA));
    Vec3V angularB = M33MulV3(invB,V3Mul(angularMaskB,worldB));
    const FloatV scaleA = FLoad(float(row.angularScaleA)), scaleB = FLoad(float(row.angularScaleB));
    const FloatV massA = FLoad(x.inverseMass * float(row.linearScaleA));
    const FloatV massB = FLoad(y.inverseMass * float(row.linearScaleB));

    FloatV basisError = FZero();
    if (!row.disablePreprocessing && source.m_solveHint >= BT_TGS_HINT_EQUALITY && !source.m_angular)
    {
        for (int i = 0; i < rows.size(); ++i)
        {
            const PreparedRow& basis = rows[i];
            if (basis.owner != row.owner || !basis.source.m_angular || basis.source.m_solveHint != BT_TGS_HINT_EQUALITY)
                continue;
            const Vec3V ax = M33MulV3(invA, V3Mul(angularMaskA, V3LoadU(vector(basis.source.m_angularA))));
            const Vec3V bx = M33MulV3(invB, V3Mul(angularMaskB, V3LoadU(vector(basis.source.m_angularB))));
            const FloatV denominator = FAdd(FMul(scaleA, V3Dot(ax, ax)), FMul(scaleB, V3Dot(bx, bx)));
            if (!BAllEq(FIsGrtr(denominator, FLoad(float(basis.minResponseThreshold))), BTTTT()))
                continue;
            const FloatV numerator = FAdd(FMul(scaleA, V3Dot(angularA, ax)), FMul(scaleB, V3Dot(angularB, bx)));
            const FloatV projection = FMul(numerator, FRecip(denominator));
            angularA = V3Sub(angularA, V3Scale(ax, projection));
            angularB = V3Sub(angularB, V3Scale(bx, projection));
            if (hook)
            {
                worldA=V3Sub(worldA,V3Scale(V3LoadU(vector(basis.source.m_angularA)),projection));
                worldB=V3Sub(worldB,V3Scale(V3LoadU(vector(basis.source.m_angularB)),projection));
            }
            const FloatV movement = FAdd(V3Dot(ax, V3LoadU(x.deltaAngular)), V3Dot(bx, V3LoadU(y.deltaAngular)));
            basisError = FAdd(basisError, FMul(projection, FAdd(FLoad(float(basis.source.m_geometricError)), movement)));
        }
    }

    const FloatV responseA = FScaleAdd(massA, V3Dot(projectedLinearA, projectedLinearA), V3SumElems(V3Mul(V3Scale(angularA, scaleA), angularA)));
    const FloatV responseB = FScaleAdd(massB, V3Dot(projectedLinearB, projectedLinearB), V3SumElems(V3Mul(V3Scale(angularB, scaleB), angularB)));
    const FloatV unit = FAdd(responseA, responseB);
    const FloatV reciprocal = FSel(FIsGrtr(unit, FZero()), FRecip(unit), FZero());
    FloatV bias = FZero();
    const FloatV target = FLoad(float(row.targetVelocity));
    if (positionIteration || source.m_keepBias)
    {
        const Vec3V movedA = V3Sub(V3Add(ra, V3LoadU(x.deltaLinear)), initialA);
        const Vec3V movedB = V3Sub(V3Add(rb, V3LoadU(y.deltaLinear)), initialB);
        FloatV motion = FAdd(V3Dot(linearA, movedA), V3Dot(linearB, movedB));
        if (row.projection)
            motion = FAdd(motion,extraMotion);
        else if (source.m_angular)
            motion = FAdd(motion, FAdd(V3Dot(angularA, V3LoadU(x.deltaAngular)), V3Dot(angularB, V3LoadU(y.deltaAngular))));
        if (!source.m_spring)
            motion = FSub(motion, FMul(target, FLoad(elapsed)));
        const FloatV biasScale = FLoad(float(row.biasScale));
        const FloatV maxBias = FLoad(float(row.maxBias));
        const FloatV minBias = (source.m_solveHint & 1) ? FLoad(-PX_MAX_F32) : FNeg(maxBias);
        const FloatV error = FSub(FLoad(float(row.initialBias)), FMul(biasScale, basisError));
        bias = FClamp(FScaleAdd(motion, biasScale, error), minBias, maxBias);
    }
    const Vec3V speedA = V3MulAdd(V3LoadU(x.linear), linearA, V3Mul(V3LoadU(x.angular), angularA));
    const Vec3V speedB = V3MulAdd(V3LoadU(y.linear), linearB, V3Mul(V3LoadU(y.angular), angularB));
    const FloatV speed = V3SumElems(V3Add(speedA, speedB));
    const FloatV scale = source.m_spring ? FOne() : reciprocal;
    const FloatV velocityMultiplier = FMul(scale, FLoad(float(row.velocityMultiplier)));
    const FloatV constant = FMul(scale, FAdd(bias, target));
    if(row.projection && (!hook || hook->op==TgsCustom))
    {
        float rhs;
        FStore(constant,&rhs);
        auto& p=*row.projection;
        if(positionIteration) { ++p.positionCount; p.lastPositionRhs=rhs; }
        else { ++p.velocityCount; p.lastVelocityRhs=rhs; }
    }
    const FloatV old = FLoad(float(row.impulse));
    FloatV next;
    if (hook)
    {
        float responseValue,rhsValue,multiplier;
        FStore(unit,&responseValue);
        FStore(constant,&rhsValue);
        FStore(velocityMultiplier,&multiplier);
        PxVec3 wa,wb;
        V3StoreU(worldA,wa);
        V3StoreU(worldB,wb);
        hook->sample(row,a,b,vector(wa),vector(wb),true,responseValue,rhsValue,multiplier,skip);
        if (hook->op==TgsInspect) return;
        next=FLoad(float(hook->requested(responseValue)));
    }
    else next = FClamp(FAdd(old, FScaleAdd(velocityMultiplier, speed, constant)),
        FLoad(float(row.source.m_minImpulse)), FLoad(float(row.source.m_maxImpulse)));
    const FloatV impulse = FSub(next, old);
    float applied;
    FStore(next, &applied);
    if (row.reportResiduals && (!hook || hook->op!=TgsSeed))
    {
        float multiplier;
        FStore(velocityMultiplier, &multiplier);
        row.recordResidual(positionIteration,applied-row.impulse,multiplier);
    }
    row.impulse = applied;
    if(row.projection && (!hook || hook->op==TgsCustom))
    {
        if(positionIteration) row.projection->positionImpulse=applied;
        else row.projection->velocityImpulse=applied;
    }
    if (activeA)
    {
        if(a.retained){
            auto& t=*a.retained;
            V3StoreU(V3ScaleAdd(projectedLinearA,FMul(impulse,massA),V3LoadU(t.nativeV)),t.nativeV);
            V3StoreU(V3ScaleAdd(angularA,FMul(impulse,scaleA),V3LoadU(t.nativeW)),t.nativeW);
        }
        V3StoreU(V3ScaleAdd(projectedLinearA, FMul(impulse, massA), V3LoadU(x.linear)), a.native.linear);
        V3StoreU(V3ScaleAdd(angularA, FMul(impulse, scaleA), V3LoadU(x.angular)), a.native.angular);
    }
    if (activeB)
    {
        if(b.retained){
            auto& t=*b.retained;
            V3StoreU(V3ScaleAdd(projectedLinearB,FMul(impulse,massB),V3LoadU(t.nativeV)),t.nativeV);
            V3StoreU(V3ScaleAdd(angularB,FMul(impulse,scaleB),V3LoadU(t.nativeW)),t.nativeW);
        }
        V3StoreU(V3ScaleAdd(projectedLinearB, FMul(impulse, massB), V3LoadU(y.linear)), b.native.linear);
        V3StoreU(V3ScaleAdd(angularB, FMul(impulse, scaleB), V3LoadU(y.angular)), b.native.angular);
    }
    if (hook && (!x.linear.isFinite() || !y.linear.isFinite() || !x.angular.isFinite() || !y.angular.isFinite()))
        btHook::fail("nonfinite native TGS response");
}
void solveRow(PreparedRow& r,const btAlignedObjectArray<PreparedRow>& rows,
    btAlignedObjectArray<BodyState>& bodies,
    btScalar elapsed,bool positionIteration, const TgsVisit* hook=nullptr)
{
    BodyState& a=bodies[r.bodyA];BodyState& b=bodies[r.bodyB];
    const bool inactive=!(isDynamic(a)&&a.body->isActive())&&!(isDynamic(b)&&b.body->isActive());
    if (inactive && (!hook || hook->op!=TgsInspect))
    {
        if (hook && hook->op==TgsSeed) btHook::fail("inactive scalar TGS seed");
        return;
    }
    const btPhysXTgs1DRow& s=r.source;
    btVector3 aa,ab,ra,rb;
    btScalar projectedMotion=0;
    if(const auto* p=r.projection)
    {
        // D=(R(t)-R(0)) R(0)^t gives exactly zero at the initial pose.
        const auto delta=[](const BodyState& b){
            const auto& base=b.initial.getBasis();
            return (b.body->getCenterOfMassTransform().getBasis()-base)*base.transpose();
        };
        const btMatrix3x3 da=delta(a),db=delta(b);
        ra=da*r.initialRA; rb=db*r.initialRB;
        const btVector3 ca=da*p->correction[0],cb=db*p->correction[1];
        aa=s.m_angularA+ra.cross(s.m_linearA)+ca.cross(p->locked[0]);
        ab=s.m_angularB+rb.cross(s.m_linearB)+cb.cross(p->locked[1]);
        if(positionIteration || s.m_keepBias)
            projectedMotion=s.m_linearA.dot(a.deltaLinear+ra)+s.m_linearB.dot(b.deltaLinear+rb)+
                ca.dot(p->locked[0])+cb.dot(p->locked[1])+
                p->spin[0].dot(a.deltaAngular)+p->spin[1].dot(b.deltaAngular);
    }
    else
    {
        ra=a.body->getCenterOfMassTransform().getBasis()*(a.initial.getBasis().transpose()*r.initialRA);
        rb=b.body->getCenterOfMassTransform().getBasis()*(b.initial.getBasis().transpose()*r.initialRB);
        aa=r.angularOffsetA+ra.cross(s.m_linearA);
        ab=r.angularOffsetB+rb.cross(s.m_linearB);
    }
    btScalar orthogonalBasisError=0;
    if(!r.disablePreprocessing&&s.m_solveHint>=BT_TGS_HINT_EQUALITY&&!s.m_angular)
    {
        // DyTGSContactPrep.cpp re-orthogonalizes the changing angular part
        // of linear equality Jacobians against rotational locked axes.
        for(int i=0;i<rows.size();++i)
        {
            const PreparedRow& basis=rows[i];
            if(basis.owner!=r.owner||!basis.source.m_angular||
               basis.source.m_solveHint!=BT_TGS_HINT_EQUALITY)continue;
            const btVector3& ba=basis.source.m_angularA;
            const btVector3& bb=basis.source.m_angularB;
            btScalar denominator=0,numerator=0;
            if(isDynamic(a))
            {
                const btVector3 weighted=a.inverseInertia*ba;
                denominator+=basis.angularScaleA*ba.dot(weighted);
                numerator+=r.angularScaleA*aa.dot(weighted);
            }
            if(isDynamic(b))
            {
                const btVector3 weighted=b.inverseInertia*bb;
                denominator+=basis.angularScaleB*bb.dot(weighted);
                numerator+=r.angularScaleB*ab.dot(weighted);
            }
            if(denominator<=basis.minResponseThreshold)continue;
            const btScalar projection=numerator/denominator;
            aa-=projection*ba;
            ab-=projection*bb;
            orthogonalBasisError+=projection*(basis.source.m_geometricError+
                ba.dot(a.deltaAngular)+bb.dot(b.deltaAngular));
        }
    }
    const btScalar unit=response(a,b,r,s.m_linearA,aa,s.m_linearB,ab);
    if (unit<=0 && !s.m_spring)
    {
        if (hook)
        {
            if (hook->op!=TgsInspect) btHook::fail("zero scalar TGS response");
            hook->sample(r,a,b,aa,ab,false,unit,0,0,true);
        }
        else if(r.reportResiduals) r.recordResidual(positionIteration,0,0);
        return;
    }
    btScalar bias=0;
    if(positionIteration||s.m_keepBias)
    {
        btScalar motion=projectedMotion;
        if(!r.projection)
        {
            motion=s.m_linearA.dot(a.deltaLinear+ra-r.initialRA)+s.m_linearB.dot(b.deltaLinear+rb-r.initialRB);
            if(s.m_angular)motion+=aa.dot(a.deltaAngular)+ab.dot(b.deltaAngular);
        }
        if(!s.m_spring)motion-=r.targetVelocity*elapsed;
        bias=btClamped(r.initialBias+r.biasScale*(motion-orthogonalBasisError),
            (s.m_solveHint&1)?-SIMD_INFINITY:-r.maxBias,r.maxBias);
    }
    const btScalar speed=projectedVelocity(a,s.m_linearA,aa)+
        projectedVelocity(b,s.m_linearB,ab);
    if(r.projection && (!hook || hook->op==TgsCustom) && (positionIteration || !s.m_spring))
    {
        auto& p=*r.projection;
        const btScalar rhs=(bias+r.targetVelocity)*(s.m_spring?btScalar(1):btScalar(1)/unit);
        if(positionIteration) { ++p.positionCount; p.lastPositionRhs=rhs; }
        else { ++p.velocityCount; p.lastVelocityRhs=rhs; }
    }
    const btScalar update=s.m_spring?
        (positionIteration?bias+r.targetVelocity+r.velocityMultiplier*speed:btScalar(0)):
        (bias+r.targetVelocity+r.velocityMultiplier*speed)/unit;
    btScalar next;
    if (hook)
    {
        const bool skip=inactive || (s.m_spring && !positionIteration);
        const btScalar scale=s.m_spring?btScalar(1):btScalar(1)/unit;
        hook->sample(r,a,b,aa,ab,false,unit,(bias+r.targetVelocity)*scale,r.velocityMultiplier*scale,skip);
        if (hook->op==TgsInspect || skip) return;
        next=hook->requested(unit);
    }
    else next=btClamped(r.impulse+update,s.m_minImpulse,s.m_maxImpulse);
    const btScalar delta=next-r.impulse;r.impulse=next;
    if(r.projection && (!hook || hook->op==TgsCustom) && (positionIteration || !s.m_spring))
    {
        if(positionIteration) r.projection->positionImpulse=next;
        else r.projection->velocityImpulse=next;
    }
    if(r.reportResiduals && (!hook || hook->op!=TgsSeed)) r.recordResidual(positionIteration,delta,s.m_spring?r.velocityMultiplier:r.velocityMultiplier/unit);
    apply(a,s.m_linearA,aa,r.linearScaleA,r.angularScaleA,delta);
    apply(b,s.m_linearB,ab,r.linearScaleB,r.angularScaleB,delta);
    if (hook && (!btConstraintVectorFinite(a.body->getLinearVelocity()) ||
                 !btConstraintVectorFinite(b.body->getLinearVelocity()) ||
                 !btConstraintVectorFinite(a.body->getAngularVelocity()) ||
                 !btConstraintVectorFinite(b.body->getAngularVelocity())))
        btHook::fail("nonfinite scalar TGS response");
}
// A global batch for the regular path, one local batch per CPU task. Local
// tasks can have different position/velocity boundaries in the same sweep.
struct TgsBatch
{
    btHook::Batch batch;
    btAlignedObjectArray<PreparedRow>& rows;
    btAlignedObjectArray<BodyState>& bodies;
    const int first, end;
    const bool native;
    const btAlignedObjectArray<btSolverBody>* published;
    bool position=true;
    btScalar elapsed=0;

    TgsBatch(btAlignedObjectArray<PreparedRow>& r, btAlignedObjectArray<BodyState>& b,
        int begin, int limit, btScalar dt, bool useNative,
        const btAlignedObjectArray<btSolverBody>* pool=nullptr) :
        rows(r), bodies(b), first(begin), end(limit), native(useNative), published(pool)
    {
        batch.reset(BT_HOOK_TGS,dt,native,true);
        for (int i=first;i<end;++i)
            batch.add(rows[i].owner,rows[i].index);
        batch.refresh=[this](){
            for (int i=first;i<end;++i)
            {
                visit(i,TgsInspect);
                if (!published) continue;
                // CPU batches take their boundary velocities from the solver
                // pool. Other joints, SI or contact tasks may have run since
                // the last visit to this row's private TGS body state.
                auto& record=batch.rows[i-first].row;
                const int ids[]={rows[i].bodyA,rows[i].bodyB};
                for (int k=0;k<2;++k)
                {
                    auto* body=bodies[ids[k]].body;
                    const int id=body->getCompanionId();
                    if (id<0 || id>=published->size()) continue;
                    const auto& solver=(*published)[id];
                    if (solver.m_originalBody!=body) continue;
                    record.velocity[k]=solver.m_linearVelocity+solver.m_externalForceImpulse+solver.m_deltaLinearVelocity;
                    record.spin[k]=solver.m_angularVelocity+solver.m_externalTorqueImpulse+solver.m_deltaAngularVelocity;
                }
            }
        };
        batch.prepared();
        published=nullptr;
    }
    void visit(int i,TgsOperation op)
    {
        TgsVisit view{batch,i-first,op};
        const TgsVisit* selected=op==TgsCustom && !batch.rows[i-first].custom ? nullptr : &view;
        if (native) solveNativeRow(rows[i],rows,bodies,float(elapsed),position,selected);
        else solveRow(rows[i],rows,bodies,elapsed,position,selected);
    }
    void before(int iteration,bool isPosition,btScalar time)
    {
        position=isPosition;
        elapsed=time;
        batch.before(iteration,position?BT_HOOK_POSITION:BT_HOOK_VELOCITY);
    }
    bool hasSeed(int i) const
    {
        const auto& q=batch.rows[i-first];
        return q.seeded && q.seed!=0;
    }
};

// A seed is a total accumulated impulse and its matching response. Only touch
// participating endpoints, so unrelated SI rows retain their exact deltas.
void seedTgsBatches(const std::vector<std::unique_ptr<TgsBatch>>& all,
                    btAlignedObjectArray<btSolverBody>& pool, bool native)
{
    std::unordered_map<btRigidBody*,BodyState*> affected;
    for (const auto& b:all) if (b)
        for (int i=b->first;i<b->end;++i) if (b->hasSeed(i))
        {
            auto& row=b->rows[i];
            for (int k:{row.bodyA,row.bodyB})
            {
                auto& x=b->bodies[k];
                if (isDynamic(x) && x.body->isActive()) affected[x.body]=&x;
            }
        }
    if (affected.empty())
    {
        for (const auto& b:all) if (b)
            for (int i=b->first;i<b->end;++i)
                if (b->hasSeed(i)) btHook::fail("inactive TGS seed");
        return;
    }
    for (int j=0;j<pool.size();++j)
    {
        auto& s=pool[j];
        auto it=affected.find(s.m_originalBody);
        if (it==affected.end()) continue;
        auto& x=*it->second;
        x.body->setLinearVelocity(s.m_linearVelocity+s.m_externalForceImpulse+s.m_deltaLinearVelocity);
        x.body->setAngularVelocity(s.m_angularVelocity+s.m_externalTorqueImpulse+s.m_deltaAngularVelocity);
        if (native) x.native.importVelocity(*x.body);
    }
    for (const auto& b:all) if (b)
        for (int i=b->first;i<b->end;++i)
            if (b->hasSeed(i)) b->visit(i,TgsSeed);
    for (auto& item:affected)
    {
        auto& x=*item.second;
        if (native) x.native.publishVelocity(*x.body);
        if (!btConstraintVectorFinite(x.body->getLinearVelocity()) ||
            !btConstraintVectorFinite(x.body->getAngularVelocity()))
            btHook::fail("invalid TGS seed response");
    }
    for (int j=0;j<pool.size();++j)
    {
        auto& s=pool[j];
        if (!affected.count(s.m_originalBody)) continue;
        s.m_deltaLinearVelocity=s.m_originalBody->getLinearVelocity()-s.m_linearVelocity-s.m_externalForceImpulse;
        s.m_deltaAngularVelocity=s.m_originalBody->getAngularVelocity()-s.m_angularVelocity-s.m_externalTorqueImpulse;
    }
}

btConstraintStatus appendRigidRows(btAlignedObjectArray<PreparedRow>& rows, btAlignedObjectArray<BodyState>& bodies,
    btTypedConstraint* owner, const btPhysXTgsJointRows& source, btScalar dt, btScalar h,
    btScalar lengthScale, btScalar erp, bool native)
{
    const int first=rows.size();
    auto* extension=dynamic_cast<btBackendPreparation*>(owner);
    const int a=findBody(bodies,&owner->getRigidBodyA());
    const int b=findBody(bodies,&owner->getRigidBodyB());
    bodies[a].tgsOwned=true;bodies[b].tgsOwned=true;
    for(int j=0;j<source.m_rows.size();++j)
    {
        PreparedRow r;r.owner=owner;r.index=j;r.bodyA=a;r.bodyB=b;
        r.source=source.m_rows[j];
        if(extension) r.projection=extension->prepared1D(j);
        r.reportResiduals=source.m_reportResiduals;
        if(r.source.m_driveLimitIsForce){r.source.m_minImpulse*=dt;r.source.m_maxImpulse*=dt;}
        r.disablePreprocessing=owner->getPhysXTgsSettings().m_disablePreprocessing;
        r.minResponseThreshold=owner->getPhysXTgsSettings().m_minResponseThreshold;
        r.initialRA=(r.source.m_hasAnchors?r.source.m_anchorA:source.m_anchorA)-bodies[a].initial.getOrigin();
        r.initialRB=(r.source.m_hasAnchors?r.source.m_anchorB:source.m_anchorB)-bodies[b].initial.getOrigin();
        if(auto* p=r.projection)
        {
            p->ready=false;
            if(!r.disablePreprocessing)
                return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"projected rows require a fixed basis",j);
            for(int k=0;k<2;++k)
                if(!btConstraintVectorFinite(p->arm[k]) || !btConstraintVectorFinite(p->correction[k]) ||
                   !btConstraintVectorFinite(p->locked[k]) || !btConstraintVectorFinite(p->spin[k]))
                    return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"nonfinite projection geometry",j);
            r.initialRA=p->arm[0];
            r.initialRB=p->arm[1];
        }
        r.linearScaleA=source.m_linearMassScaleA;r.linearScaleB=source.m_linearMassScaleB;
        r.angularScaleA=source.m_angularMassScaleA;r.angularScaleB=source.m_angularMassScaleB;
        rows.push_back(r);
    }
    sortRows(rows,first);
    preprocessRows(rows,first,bodies);
    for(int j=first;j<rows.size();++j)
    {
        PreparedRow& row=rows[j];
        row.angularOffsetA=row.source.m_angular?row.source.m_angularA:btVector3(0,0,0);
        row.angularOffsetB=row.source.m_angular?row.source.m_angularB:btVector3(0,0,0);
        if(!prepareRow(row,bodies,dt,h,
            lengthScale,erp,native))
        return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid TGS backend row",row.index);
    }
    return btConstraintStatus();
}

btPhysXTgsFeedback rigidFeedback(const btAlignedObjectArray<PreparedRow>& rows,
    btTypedConstraint* owner, const btPhysXTgsJointRows& input, btScalar dt)
{
    btPhysXTgsFeedback feedback;
    for(int k=0;k<rows.size();++k)if(rows[k].owner==owner)
    {
        feedback.m_residual.add(rows[k].residual);
        if(!rows[k].source.m_outputForce)continue;
        const PreparedRow& r=rows[k];const btPhysXTgs1DRow& v=r.source;
        const btVector3 aa=r.projection?v.m_angularA:r.angularOffsetA+r.initialRA.cross(v.m_linearA);
        const btVector3 ab=r.projection?v.m_angularB:r.angularOffsetB+r.initialRB.cross(v.m_linearB);
        feedback.m_forceA+=v.m_linearA*(r.impulse/dt);feedback.m_forceB+=v.m_linearB*(r.impulse/dt);
        feedback.m_torqueA+=aa*(r.impulse/dt);feedback.m_torqueB+=ab*(r.impulse/dt);
        feedback.m_linearImpulse+=v.m_linearA*r.impulse;
        feedback.m_angularImpulse+=(r.projection?aa:r.angularOffsetA+v.m_linearA.cross(r.initialRA))*r.impulse;
    }
    btPhysXFinishJointFeedback(feedback, input.m_body0WorldOffset, input.m_breakForce, input.m_breakTorque, dt);
    return feedback;
}
}

// The articulation world uses the very same rigid preparation and sweep.
// Its shared body registry owns the transforms and integrated motion.
struct btPhysXTgsRigidJointBlock::Impl
{
    btAlignedObjectArray<BodyState> bodies;
    btAlignedObjectArray<PreparedRow> rows;
};
btPhysXTgsRigidJointBlock::btPhysXTgsRigidJointBlock() : m_impl(new Impl) {}
btPhysXTgsRigidJointBlock::~btPhysXTgsRigidJointBlock() { delete m_impl; }

btConstraintStatus btPhysXTgsRigidJointBlock::prepare(btTypedConstraint& owner, const btPhysXTgsJointRows& source,
    const btPhysXTgsStep& step)
{
    m_impl->rows.resize(0);
    m_impl->bodies.resize(0);
    for (int j = 0; j < source.m_rows.size(); ++j)
        if (!btPhysXTgsValidJointRow(source.m_rows[j]))
            return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, "invalid TGS row contract", j);
    return appendRigidRows(m_impl->rows, m_impl->bodies, &owner, source, step.m_dt, step.m_positionDt,
        1, 1 / btSqrt(btScalar(step.m_positions)), false);
}

btConstraintStatus btPhysXTgsRigidJointBlock::solveIteration(btPhysXTgsRigidBody* a, btPhysXTgsRigidBody* b,
    const btPhysXTgsStep& step, int iteration)
{
    btPhysXTgsRigidBody* working[] = {a, b};
    for (int i = 0; i < m_impl->bodies.size(); ++i)
    {
        BodyState& body = m_impl->bodies[i];
        if (!isDynamic(body)) continue;
        if (!working[i]) return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME, "missing TGS rigid endpoint");
        const btPhysXTgsRigidBodyState state = working[i]->getState();
        body.body->setLinearVelocity(state.m_linearVelocity);
        body.body->setAngularVelocity(state.m_angularVelocity);
        body.deltaLinear = state.m_pose.getOrigin() - body.initial.getOrigin();
        body.deltaAngular = working[i]->getIntegratedAngularMotion();
    }
    for (int i = 0; i < m_impl->rows.size(); ++i)
        solveRow(m_impl->rows[i], m_impl->rows, m_impl->bodies,
            step.elapsedPositionTime(iteration), step.isPositionIteration(iteration));
    for (int i = 0; i < m_impl->bodies.size(); ++i)
    {
        BodyState& body = m_impl->bodies[i];
        if (!isDynamic(body)) continue;
        btConstraintStatus status = working[i]->setVelocities(body.body->getLinearVelocity(), body.body->getAngularVelocity());
        if (!status.isOk()) return status;
    }
    return btConstraintStatus();
}

btPhysXTgsFeedback btPhysXTgsRigidJointBlock::feedback(btTypedConstraint& owner, const btPhysXTgsJointRows& source, btScalar dt) const
{
    return rigidFeedback(m_impl->rows, &owner, source, dt);
}

btPhysXTgsDynamicsWorld::btPhysXTgsDynamicsWorld(btDispatcher* dispatcher,
    btBroadphaseInterface* broadphase,btCollisionConfiguration* configuration)
    :btDiscreteDynamicsWorld(dispatcher,broadphase,0,configuration),
     m_lifecycle(*this),m_defaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS),m_contactRouting(*this),
     m_positionIterations(4),m_velocityIterations(1),m_preparedRowCount(0),
     m_bulletJointRowCount(0),m_bulletContactRowCount(0),m_interleavedIterationCount(0),
     m_lengthScale(1),m_biasCoefficient(btScalar(1)),m_maxLinearVelocity(SIMD_INFINITY),m_maxAngularVelocity(100),
     m_customBiasCoefficient(false),m_nativeFloatArithmetic(false),m_tgsStatus() {}

void btPhysXTgsDynamicsWorld::setDefaultConstraintBackend(btConstraintSolverBackend backend)
{
    if(backend!=BT_CONSTRAINT_BACKEND_BULLET && backend!=BT_CONSTRAINT_BACKEND_PHYSX_TGS)
        m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid constraint backend");
    else m_defaultBackend=backend;
}

btConstraintStatus btPhysXTgsDynamicsWorld::setConstraintBackend(
    btTypedConstraint* constraint,btConstraintSolverBackend backend)
{
    if(m_lifecycle.busy() || !constraint || (backend!=BT_CONSTRAINT_BACKEND_BULLET &&
        backend!=BT_CONSTRAINT_BACKEND_PHYSX_TGS))
        return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid constraint backend selection");
    bool present=false;
    for(int i=0;i<m_constraints.size();++i)if(m_constraints[i]==constraint){present=true;break;}
    if(!present)return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,
        "constraint must be added to the world before selecting its backend");
    for(int i=0;i<m_backendChoices.size();++i)if(m_backendChoices[i].constraint==constraint)
    {m_backendChoices[i].backend=backend;return btConstraintStatus();}
    m_backendChoices.push_back(BackendChoice(constraint,backend));
    return btConstraintStatus();
}

btConstraintSolverBackend btPhysXTgsDynamicsWorld::getConstraintBackend(
    const btTypedConstraint* constraint) const
{
    for(int i=0;i<m_backendChoices.size();++i)
        if(m_backendChoices[i].constraint==constraint)return m_backendChoices[i].backend;
    return m_defaultBackend;
}

void btPhysXTgsDynamicsWorld::addConstraint(btTypedConstraint* constraint,bool disableCollision)
{
    if (!m_lifecycle.busy() && constraint && m_lifecycle.accepts(constraint))
        btDiscreteDynamicsWorld::addConstraint(constraint,disableCollision);
}

void btPhysXTgsDynamicsWorld::removeConstraint(btTypedConstraint* constraint)
{
    if (m_lifecycle.busy() || !constraint) return;
    if (constraint->getConstraintType() == PHYSX_CUSTOM_CONSTRAINT_TYPE)
    {
        btPhysXCustomConstraint* custom = static_cast<btPhysXCustomConstraint*>(constraint);
        if (m_lifecycle.find(custom->getId()) == custom) { custom->release(); return; }
    }
    m_lifecycle.forgetting(constraint);
    for(int i=m_backendChoices.size()-1;i>=0;--i)
        if(m_backendChoices[i].constraint==constraint)m_backendChoices.removeAtIndex(i);
    btDiscreteDynamicsWorld::removeConstraint(constraint);
}

void btPhysXTgsDynamicsWorld::removeCollisionObject(btCollisionObject* object)
{
    if (m_lifecycle.busy()) return;
    if (!btRigidBody::upcast(object)) m_contactRouting.removeObject(object);
    btDiscreteDynamicsWorld::removeCollisionObject(object);
}

void btPhysXTgsDynamicsWorld::removeRigidBody(btRigidBody* body)
{
    if (m_lifecycle.busy()) return;
    m_lifecycle.removeBody(body);
    m_contactRouting.removeObject(body);
    btDiscreteDynamicsWorld::removeRigidBody(body);
}

void btPhysXTgsDynamicsWorld::setTgsIterations(int positions,int velocities)
{
    if(!btPhysXTgsValidIterationCounts(positions,velocities))
        m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid TGS iteration count");
    else
    {
        m_positionIterations=positions;m_velocityIterations=velocities;
        // DyTGSDynamics.cpp derives the CPU island bias from position iterations.
        if(!m_customBiasCoefficient)m_biasCoefficient=btScalar(2)/btSqrt(btScalar(positions));
        m_tgsStatus=btConstraintStatus();
    }
}
btConstraintStatus btPhysXTgsDynamicsWorld::setTgsVelocityLimits(btScalar linear,btScalar angular)
{
    if(!btConstraintScalarFinite(linear)||!btConstraintScalarFinite(angular)||linear<0||angular<0)
        return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid TGS velocity limit");
    m_maxLinearVelocity=linear;m_maxAngularVelocity=angular;return btConstraintStatus();
}
void btPhysXTgsDynamicsWorld::setTgsLengthScale(btScalar scale)
{
    if(!btConstraintScalarFinite(scale)||scale<=0)
        m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid TGS length scale");
    else m_lengthScale=scale;
}
void btPhysXTgsDynamicsWorld::setTgsBiasCoefficient(btScalar coefficient)
{
    if(!btConstraintScalarFinite(coefficient)||coefficient<0||coefficient>2)
        m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid TGS bias coefficient");
    else {m_biasCoefficient=coefficient;m_customBiasCoefficient=true;}
}
int btPhysXTgsDynamicsWorld::stepSimulation(btScalar dt,int maxSubSteps,btScalar fixedDt)
{
    if(m_lifecycle.busy()) return -1;
    m_tgsStatus=btConstraintStatus();
    m_contactRouting.m_status = btConstraintStatus();
    if(!btConstraintScalarFinite(dt)||dt<0||maxSubSteps<0||(maxSubSteps>0&&(!btConstraintScalarFinite(fixedDt)||fixedDt<=0)))
    {m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid simulation time step");return -1;}
    // Reject unsupported categories before Bullet consumes forces, advances its
    // local time, or derives kinematic velocities. Providers must be idempotent.
    for(int i=0;i<m_constraints.size();++i)if(m_constraints[i]->isEnabled()&&(i<m_backendChoices.size() && m_backendChoices[i].constraint==m_constraints[i] ? m_backendChoices[i].backend : getConstraintBackend(m_constraints[i]))==BT_CONSTRAINT_BACKEND_PHYSX_TGS)
    {
        if(!m_lifecycle.simulated(*m_constraints[i]) || m_constraints[i]->isPhysXBroken() || m_constraints[i]->getConstraintType()==PHYSX_CUSTOM_CONSTRAINT_TYPE) continue;
        btPhysXTgsJointRows check;
        check.m_nativeFloatArithmetic=m_nativeFloatArithmetic;
        if(!m_constraints[i]->getPhysXTgsJointRows(check))
        {m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"constraint has no valid TGS row adapter",i);return -1;}
    }
    // Per-attempt host bookkeeping. The external snapshot owns the bodies.
    const bool guarded=btTwo::protectedWorld==this;
    btAlignedObjectArray<btPhysXConstraintBreak> oldEvents;
    btAlignedObjectArray<btTypedConstraint*> oldSuspended;
    int oldSubstep=0,oldFirstBreak=0;
    if(guarded){
        oldEvents.copyFromArray(m_lifecycle.m_events);
        oldSuspended.copyFromArray(m_lifecycle.m_suspendedCollisionRefs);
        oldFirstBreak=m_lifecycle.m_firstBreak;
        oldSubstep=m_lifecycle.m_substep;
    }
    if(auto* a=d6lr::current; a && a->world==this && !a->actors){
        auto& l=m_lifecycle;
        auto save=[](const auto& src){
            using List=typename std::decay<decltype(src)>::type;
            auto dst=std::make_shared<List>();dst->copyFromArray(src);return dst;
        };
        a->actors=[this,events=save(l.m_events),refs=save(l.m_suspendedCollisionRefs),
            advance=save(l.m_advance),sleep=save(l.m_sleep),wake=save(l.m_wake),
            first=l.m_firstBreak,index=l.m_substep]() {
            auto& life=m_lifecycle;
            if(life.m_running)life.endSimulation();
            life.m_events.copyFromArray(*events);
            life.m_suspendedCollisionRefs.copyFromArray(*refs);
            life.m_firstBreak=first;life.m_substep=index;
            life.m_advance.copyFromArray(*advance);
            life.m_sleep.copyFromArray(*sleep);
            life.m_wake.copyFromArray(*wake);
            // Prepared rows and contact impulses belong to the rejected run.
            m_preparedRowCount=m_bulletJointRowCount=m_bulletContactRowCount=m_interleavedIterationCount=0;
            auto& r=m_contactRouting;
            r.m_reporting=false;r.m_completed=false;r.m_solveFailed=false;
            r.m_blocks.resize(0);r.m_bodies.resize(0);r.m_bodyIndices.resize(0);
            r.m_patchHistory.clear();
            r.m_normalRows=r.m_frictionRows=r.m_torsionalRows=r.m_manifoldCount=0;
        };
        a->entered=true;
    }
    int result=-1;
    try{
        m_lifecycle.beginSimulation();
        result=btDiscreteDynamicsWorld::stepSimulation(dt,maxSubSteps,fixedDt);
    }catch(...){
        if(!guarded)throw;
        m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"protected callback failure");
    }
    m_lifecycle.endSimulation();
    if(guarded && (!m_tgsStatus.isOk() || result!=1)){
        m_lifecycle.m_events.copyFromArray(oldEvents);
        m_lifecycle.m_suspendedCollisionRefs.copyFromArray(oldSuspended);
        m_lifecycle.m_firstBreak=oldFirstBreak;
        m_lifecycle.m_substep=oldSubstep;
        m_contactRouting.resetSceneReports();
    }
    return m_tgsStatus.isOk()?result:-1;
}

void btPhysXTgsDynamicsWorld::internalSingleStepSimulation(btScalar dt)
{
    if(!m_tgsStatus.isOk()) return;
    m_contactRouting.beginSceneReports(m_lifecycle.m_substep);
    btHook::Run* hook=btHook::current;
    if (hook && hook->world==this && !hook->inside)
    {
        try
        {
            btHook::WorldScope scope(*hook,*this);
            try
            {
                if(m_lifecycle.beginSubstep(dt)) solveSingleStep(dt);
                else m_tgsStatus=m_lifecycle.getStatus();
            }
            catch (...) { scope.reject();throw; }
        }
        catch (const btHook::Abort& e)
        {
            m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,
                e.reason?e.reason:"solver hook rejected");
        }
        catch (...) { m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"solver extension failure"); }
    }
    else if(m_lifecycle.beginSubstep(dt)) solveSingleStep(dt);
    else m_tgsStatus=m_lifecycle.getStatus();
    m_contactRouting.finishSceneReports(m_tgsStatus, m_lifecycle);
}

namespace { namespace btIdleKernel
{
// DyTGSDynamics.cpp stores angular velocity in the square-root inertia basis.
// Keep that value across iterations. Import only changes from another solver.
struct NativeBodyState
{
    physx::PxVec3 position, linear, angular, deltaLinear, deltaAngular, publishedAngular;
    physx::PxVec3 linearMask, angularMask;
    physx::PxQuat initialRotation, deltaRotation;
    physx::PxMat33 sqrtInverseInertia, sqrtInertia;
    float inverseMass;

    void initialize(const btRigidBody& body, bool dynamic)
    {
        using namespace physx;
        using namespace btPhysXTgsNativeMath;
        position = vector(body.getCenterOfMassPosition());
        initialRotation = rotation(body.getCenterOfMassRotation());
        deltaRotation = PxQuat(PxIdentity);
        deltaLinear = deltaAngular = PxVec3(0.f);
        inverseMass = dynamic && body.getInvMass() > 0 ? 1.f / float(body.getMass()) : 0.f;
        linearMask = vector(btPhysXTgsAxisMask(body.getLinearFactor()));
        angularMask = vector(btPhysXTgsAxisMask(body.getAngularFactor()));
        PxVec3 inverseRoot(0.f), root(0.f);
        if (dynamic)
        {
            const btVector3 inertia = body.getLocalInertia();
            for (int i = 0; i < 3; ++i)
            {
                const float value = float(inertia[i]);
                if (value > 0.f)
                {
                    inverseRoot[i] = PxSqrt(1.f / value);
                    root[i] = 1.f / inverseRoot[i];
                }
            }
        }
        const PxMat33Padded basis(initialRotation);
        Cm::transformInertiaTensor(inverseRoot, basis, sqrtInverseInertia);
        Cm::transformInertiaTensor(root, basis, sqrtInertia);
        linear = dynamic ? vector(body.getLinearVelocity()).multiply(linearMask) : PxVec3(0.f);
        publishedAngular = dynamic ? vector(body.getAngularVelocity()).multiply(angularMask) : PxVec3(0.f);
        angular = sqrtInertia * publishedAngular;
    }

    void importVelocity(const btRigidBody& body)
    {
        using btPhysXTgsNativeMath::vector;
        linear = vector(body.getLinearVelocity()).multiply(linearMask);
        const physx::PxVec3 velocity = vector(body.getAngularVelocity()).multiply(angularMask);
        angular += sqrtInertia * (velocity - publishedAngular);
        publishedAngular = velocity;
    }

    void publishVelocity(btRigidBody& body)
    {
        using btPhysXTgsNativeMath::vector;
        publishedAngular = (sqrtInverseInertia * angular).multiply(angularMask);
        body.setLinearVelocity(vector(linear));
        body.setAngularVelocity(vector(publishedAngular));
    }

    void advance(btRigidBody& body, float dt)
    {
        using namespace physx;
        using namespace btPhysXTgsNativeMath;
        linear = linear.multiply(linearMask);
        const PxVec3 displacement = linear * dt;
        position += displacement;
        deltaLinear += displacement;
        const PxVec3 omega = (sqrtInverseInertia * angular).multiply(angularMask);
        const float speedSquared = omega.magnitudeSquared();
        if (speedSquared > 0.f)
        {
            const float speed = PxSqrt(speedSquared);
            float sine, cosine;
            PxSinCos(dt * speed * .5f, sine, cosine);
            const PxVec3 imaginary = omega * (sine / speed);
            const PxQuat derivative(imaginary.x, imaginary.y, imaginary.z, 0.f);
            deltaRotation = (derivative * deltaRotation + deltaRotation * cosine).getNormalized();
        }
        deltaAngular += angular * dt;
        publishVelocity(body);
        body.setCenterOfMassPose(vector(position), rotation((deltaRotation * initialRotation).getNormalized()));
    }
};

struct BodyState
{
    BT_DECLARE_ALIGNED_ALLOCATOR();
    btRigidBody* body;
    btTransform initial;
    btMatrix3x3 inverseInertia;
    btVector3 linearMask, angularMask;
    btVector3 deltaLinear, deltaAngular;
    btVector3 initialLinear, initialAngular, savedForce, savedTorque;
    NativeBodyState native;
    int savedFlags;
    bool tgsOwned;
    BodyState() : body(0), deltaLinear(0,0,0), deltaAngular(0,0,0),savedFlags(0),tgsOwned(false) {}
};
struct PreparedRow : btPhysXTgsRowConstants
{
    BT_DECLARE_ALIGNED_ALLOCATOR();
    btPhysXTgs1DRow source;
    btTypedConstraint* owner;
    int index, bodyA, bodyB;
    bool disablePreprocessing;
    btScalar minResponseThreshold;
    btVector3 initialRA, initialRB;
    btVector3 angularOffsetA, angularOffsetB;
    btScalar linearScaleA, linearScaleB, angularScaleA, angularScaleB;
    btScalar impulse;
    PreparedRow() : owner(0), index(-1), bodyA(-1), bodyB(-1),
        linearScaleA(1),linearScaleB(1),angularScaleA(1),angularScaleB(1),
        disablePreprocessing(false),minResponseThreshold(0),impulse(0) {}
};
int findBody(btAlignedObjectArray<BodyState>& bodies, btRigidBody* body)
{
    for(int i=0;i<bodies.size();++i)if(bodies[i].body==body)return i;
    const btPhysXTgsRigidBodyState initial = btPhysXTgsReadRigidBody(*body);
    BodyState state;state.body=body;state.initial=initial.m_pose;
    state.inverseInertia=body->getInvInertiaTensorWorld();
    state.linearMask = initial.m_linearMask;
    state.angularMask = initial.m_angularMask;
    if (state.angularMask != btVector3(1, 1, 1))
    {
        state.inverseInertia = state.inverseInertia.scaled(state.angularMask);
        for (int axis = 0; axis < 3; ++axis) state.inverseInertia[axis] *= state.angularMask[axis];
    }
    state.initialLinear=initial.m_linearVelocity;state.initialAngular=initial.m_angularVelocity;
    bodies.push_back(state);return bodies.size()-1;
}
bool isDynamic(const BodyState& s)
{return btPhysXTgsClassifyRigidBody(*s.body) == BT_PHYSX_TGS_DYNAMIC;}

physx::PxVec3 prepareNativeVelocity(const btVector3& initial, const btVector3& acceleration,
    btScalar damping, btScalar limit, float dt)
{
    using namespace physx;
    using btPhysXTgsNativeMath::vector;
    PxVec3 velocity = vector(initial) + vector(acceleration) * dt;
    velocity *= PxMax(0.f, 1.f - float(damping) * dt);
    const float magnitudeSquared = velocity.magnitudeSquared();
    const float limitSquared = float(limit) * float(limit);
    if (magnitudeSquared > limitSquared)
        velocity *= PxSqrt(limitSquared / magnitudeSquared);
    return velocity;
}
btScalar projectedVelocity(const BodyState& s,const btVector3& lin,const btVector3& ang)
{return s.body->isKinematicObject()?btScalar(0):lin.dot(s.body->getLinearVelocity())+ang.dot(s.body->getAngularVelocity());}
btScalar response(const BodyState& a,const BodyState& b,const PreparedRow& row,
    const btVector3& la,const btVector3& aa,const btVector3& lb,const btVector3& ab)
{
    btScalar result=0;
    if(isDynamic(a))result+=a.body->getInvMass()*row.linearScaleA*(la*a.linearMask).length2()+
        row.angularScaleA*aa.dot(a.inverseInertia*aa);
    if(isDynamic(b))result+=b.body->getInvMass()*row.linearScaleB*(lb*b.linearMask).length2()+
        row.angularScaleB*ab.dot(b.inverseInertia*ab);
    return result;
}
void apply(BodyState& s,const btVector3& lin,const btVector3& ang,
    btScalar linearScale,btScalar angularScale,btScalar impulse)
{
    if(!isDynamic(s)||!s.body->isActive()||impulse==0)return;
    s.body->setLinearVelocity(s.body->getLinearVelocity()+
        (lin*s.linearMask)*(impulse*s.body->getInvMass()*linearScale));
    s.body->setAngularVelocity(s.body->getAngularVelocity()+
        (s.inverseInertia*ang)*(impulse*angularScale));
}
btScalar massDot(const PreparedRow& lhs,const PreparedRow& rhs,
    const btAlignedObjectArray<BodyState>& bodies)
{
    const BodyState& a=bodies[lhs.bodyA];const BodyState& b=bodies[lhs.bodyB];
    const btPhysXTgs1DRow& l=lhs.source;const btPhysXTgs1DRow& r=rhs.source;
    btScalar result=0;
    if(isDynamic(a))result+=a.body->getInvMass()*lhs.linearScaleA*l.m_linearA.dot(r.m_linearA*a.linearMask)+
        lhs.angularScaleA*l.m_angularA.dot(a.inverseInertia*r.m_angularA);
    if(isDynamic(b))result+=b.body->getInvMass()*lhs.linearScaleB*l.m_linearB.dot(r.m_linearB*b.linearMask)+
        lhs.angularScaleB*l.m_angularB.dot(b.inverseInertia*r.m_angularB);
    return result;
}
// DyConstraintSetup.cpp uses up to five quaternion Jacobi rotations, then
// rotates the three Jacobians, their errors and their target velocities.
void diagonalizeSlerp(PreparedRow* rows, const btAlignedObjectArray<BodyState>& bodies)
{
    btMatrix3x3 mass;
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)mass[i][j]=massDot(rows[i],rows[j],bodies);
    btQuaternion rotation=btQuaternion::getIdentity();
    for(int i=0;i<5;++i)
    {
        const btMatrix3x3 axes(rotation);
        const btMatrix3x3 d=axes.transpose()*mass*axes;
        const btScalar x=btFabs(d[1][2]),y=btFabs(d[0][2]),z=btFabs(d[0][1]);
        const int axis=x>y&&x>z ? 0 : y>z ? 1 : 2;
        const int j=(axis+1)%3,k=(axis+2)%3;
        const btScalar off=2*d[j][k],difference=d[j][j]-d[k][k];
        if(off==0 || btFabs(difference)>btScalar(2e6)*btFabs(off)) break;
        const btScalar w=difference/off;
        btQuaternion next(0,0,0,1);
        if(btFabs(w)>1000) next[axis]=1/(4*w);
        else
        {
            const btScalar t=1/(btFabs(w)+btSqrt(w*w+1));
            const btScalar cosine=1/btSqrt(t*t+1);
            next[axis]=btSqrt((1-cosine)/2)*(w<0?-1:1);
            next[3]=btSqrt((1+cosine)/2);
        }
        rotation=(rotation*next).normalized();
    }
    const btMatrix3x3 axes(rotation);
    const btPhysXTgs1DRow original[]={rows[0].source,rows[1].source,rows[2].source};
    for(int i=0;i<3;++i)
    {
        auto& row=rows[i].source;
        row.m_linearA.setZero();row.m_angularA.setZero();
        row.m_linearB.setZero();row.m_angularB.setZero();
        row.m_geometricError=row.m_velocityTarget=0;
        for(int j=0;j<3;++j)
        {
            const btScalar weight=axes[j][i];
            row.m_linearA+=weight*original[j].m_linearA;
            row.m_angularA+=weight*original[j].m_angularA;
            row.m_linearB+=weight*original[j].m_linearB;
            row.m_angularB+=weight*original[j].m_angularB;
            row.m_geometricError+=weight*original[j].m_geometricError;
            row.m_velocityTarget+=weight*original[j].m_velocityTarget;
        }
    }
}

void preprocessRows(btAlignedObjectArray<PreparedRow>& rows,int first,
    const btAlignedObjectArray<BodyState>& bodies)
{
    // DyConstraintSetup.cpp preprocessRows/orthogonalize: drives (eNONE)
    // retain their Jacobians; equalities form a mass-metric basis separately
    // for rotational and linear rows; inequalities project only onto that basis.
    for(int i=first;i<rows.size();++i)
    {
        if(i+2<rows.size() && !rows[i].disablePreprocessing &&
            rows[i].source.m_solveHint==BT_TGS_HINT_SLERP_SPRING &&
            rows[i+1].source.m_solveHint==BT_TGS_HINT_SLERP_SPRING &&
            rows[i+2].source.m_solveHint==BT_TGS_HINT_SLERP_SPRING &&
            rows[i].source.m_improvedSlerp)
        {
            diagonalizeSlerp(&rows[i],bodies);
            diagonalizeSlerp(&rows[i],bodies);
            i+=2;
            continue;
        }
        const int key=btPhysXTgsRowKey(rows[i].source);
        if(rows[i].disablePreprocessing || (key!=1024&&key!=1025&&key!=2048&&key!=2049))continue;
        for(int j=first;j<i;++j)
        {
            if(btPhysXTgsRowKey(rows[j].source)!=(key&~1))
                continue;
            const btScalar denominator=massDot(rows[j],rows[j],bodies);
            if(denominator<=0)continue;
            const btScalar projection=massDot(rows[i],rows[j],bodies)/denominator;
            btPhysXTgs1DRow& current=rows[i].source;
            const btPhysXTgs1DRow& basis=rows[j].source;
            current.m_linearA-=projection*basis.m_linearA;
            current.m_angularA-=projection*basis.m_angularA;
            current.m_linearB-=projection*basis.m_linearB;
            current.m_angularB-=projection*basis.m_angularB;
            current.m_geometricError-=projection*basis.m_geometricError;
            current.m_velocityTarget-=projection*basis.m_velocityTarget;
        }
    }
}
void sortRows(btAlignedObjectArray<PreparedRow>& rows,int first)
{
    for(int i=first+1;i<rows.size();++i)
    {
        PreparedRow value=rows[i];int j=i;
        while(j>first&&btPhysXTgsRowKey(value.source)<btPhysXTgsRowKey(rows[j-1].source))
        {rows[j]=rows[j-1];--j;}
        rows[j]=value;
    }
}
bool prepareRow(PreparedRow& r,const btAlignedObjectArray<BodyState>& bodies,
    btScalar dt,btScalar h,btScalar lengthScale,btScalar erp,bool nativeFloatArithmetic)
{
    btPhysXTgs1DRow& s=r.source;
    const BodyState& a=bodies[r.bodyA];const BodyState& b=bodies[r.bodyB];
    const btScalar unit=response(a,b,r,s.m_linearA,s.m_angularA,s.m_linearB,s.m_angularB);
    if(!btConstraintScalarFinite(unit)||unit<0)return false;
    const btScalar dynamicSpeed=projectedVelocity(a,s.m_linearA,s.m_angularA)+projectedVelocity(b,s.m_linearB,s.m_angularB);
    const btScalar kinematicSpeed=(a.body->isKinematicObject()?s.m_linearA.dot(a.body->getLinearVelocity())+s.m_angularA.dot(a.body->getAngularVelocity()):btScalar(0))+
        (b.body->isKinematicObject()?s.m_linearB.dot(b.body->getLinearVelocity())+s.m_angularB.dot(b.body->getAngularVelocity()):btScalar(0));
    return btPreparePhysXTgsConstants(r, s, dt, h, lengthScale, erp, unit,
        r.minResponseThreshold, dynamicSpeed, kinematicSpeed, false, nativeFloatArithmetic);
}

void solveNativeRow(PreparedRow& row, const btAlignedObjectArray<PreparedRow>& rows,
    btAlignedObjectArray<BodyState>& bodies, float elapsed, bool positionIteration)
{
    using namespace physx;
    using namespace aos;
    using btPhysXTgsNativeMath::vector;
    BodyState& a = bodies[row.bodyA];
    BodyState& b = bodies[row.bodyB];
    const bool activeA = isDynamic(a) && a.body->isActive();
    const bool activeB = isDynamic(b) && b.body->isActive();
    if ((!activeA && !activeB) || (row.source.m_spring && !positionIteration))
        return;

    const NativeBodyState& x = a.native;
    const NativeBodyState& y = b.native;
    const btPhysXTgs1DRow& source = row.source;
    const Vec3V initialA = V3LoadU(vector(row.initialRA));
    const Vec3V initialB = V3LoadU(vector(row.initialRB));
    const Vec3V ra = QuatRotate(QuatVLoadU(&x.deltaRotation.x), initialA);
    const Vec3V rb = QuatRotate(QuatVLoadU(&y.deltaRotation.x), initialB);
    const Vec3V linearA = V3LoadU(vector(source.m_linearA));
    const Vec3V linearB = V3LoadU(vector(source.m_linearB));
    const Vec3V projectedLinearA = V3Mul(linearA, V3LoadU(x.linearMask));
    const Vec3V projectedLinearB = V3Mul(linearB, V3LoadU(y.linearMask));
    const Vec3V angularMaskA = V3LoadU(x.angularMask), angularMaskB = V3LoadU(y.angularMask);
    const PxMat33& mA = x.sqrtInverseInertia;
    const PxMat33& mB = y.sqrtInverseInertia;
    const Mat33V invA(V3LoadU(mA.column0), V3LoadU(mA.column1), V3LoadU(mA.column2));
    const Mat33V invB(V3LoadU(mB.column0), V3LoadU(mB.column1), V3LoadU(mB.column2));
    Vec3V angularA = M33MulV3(invA, V3Mul(angularMaskA, V3Add(V3LoadU(vector(row.angularOffsetA)), V3Cross(ra, linearA))));
    Vec3V angularB = M33MulV3(invB, V3Mul(angularMaskB, V3Add(V3LoadU(vector(row.angularOffsetB)), V3Cross(rb, linearB))));
    const FloatV scaleA = FLoad(float(row.angularScaleA)), scaleB = FLoad(float(row.angularScaleB));
    const FloatV massA = FLoad(x.inverseMass * float(row.linearScaleA));
    const FloatV massB = FLoad(y.inverseMass * float(row.linearScaleB));

    FloatV basisError = FZero();
    if (!row.disablePreprocessing && source.m_solveHint >= BT_TGS_HINT_EQUALITY && !source.m_angular)
    {
        for (int i = 0; i < rows.size(); ++i)
        {
            const PreparedRow& basis = rows[i];
            if (basis.owner != row.owner || !basis.source.m_angular || basis.source.m_solveHint != BT_TGS_HINT_EQUALITY)
                continue;
            const Vec3V ax = M33MulV3(invA, V3Mul(angularMaskA, V3LoadU(vector(basis.source.m_angularA))));
            const Vec3V bx = M33MulV3(invB, V3Mul(angularMaskB, V3LoadU(vector(basis.source.m_angularB))));
            const FloatV denominator = FAdd(FMul(scaleA, V3Dot(ax, ax)), FMul(scaleB, V3Dot(bx, bx)));
            if (!BAllEq(FIsGrtr(denominator, FLoad(float(basis.minResponseThreshold))), BTTTT()))
                continue;
            const FloatV numerator = FAdd(FMul(scaleA, V3Dot(angularA, ax)), FMul(scaleB, V3Dot(angularB, bx)));
            const FloatV projection = FMul(numerator, FRecip(denominator));
            angularA = V3Sub(angularA, V3Scale(ax, projection));
            angularB = V3Sub(angularB, V3Scale(bx, projection));
            const FloatV movement = FAdd(V3Dot(ax, V3LoadU(x.deltaAngular)), V3Dot(bx, V3LoadU(y.deltaAngular)));
            basisError = FAdd(basisError, FMul(projection, FAdd(FLoad(float(basis.source.m_geometricError)), movement)));
        }
    }

    const FloatV responseA = FScaleAdd(massA, V3Dot(projectedLinearA, projectedLinearA), V3SumElems(V3Mul(V3Scale(angularA, scaleA), angularA)));
    const FloatV responseB = FScaleAdd(massB, V3Dot(projectedLinearB, projectedLinearB), V3SumElems(V3Mul(V3Scale(angularB, scaleB), angularB)));
    const FloatV unit = FAdd(responseA, responseB);
    const FloatV reciprocal = FSel(FIsGrtr(unit, FZero()), FRecip(unit), FZero());
    FloatV bias = FZero();
    const FloatV target = FLoad(float(row.targetVelocity));
    if (positionIteration || source.m_keepBias)
    {
        const Vec3V movedA = V3Sub(V3Add(ra, V3LoadU(x.deltaLinear)), initialA);
        const Vec3V movedB = V3Sub(V3Add(rb, V3LoadU(y.deltaLinear)), initialB);
        FloatV motion = FAdd(V3Dot(linearA, movedA), V3Dot(linearB, movedB));
        if (source.m_angular)
            motion = FAdd(motion, FAdd(V3Dot(angularA, V3LoadU(x.deltaAngular)), V3Dot(angularB, V3LoadU(y.deltaAngular))));
        if (!source.m_spring)
            motion = FSub(motion, FMul(target, FLoad(elapsed)));
        const FloatV biasScale = FLoad(float(row.biasScale));
        const FloatV maxBias = FLoad(float(row.maxBias));
        const FloatV minBias = (source.m_solveHint & 1) ? FLoad(-PX_MAX_F32) : FNeg(maxBias);
        const FloatV error = FSub(FLoad(float(row.initialBias)), FMul(biasScale, basisError));
        bias = FClamp(FScaleAdd(motion, biasScale, error), minBias, maxBias);
    }
    const Vec3V speedA = V3MulAdd(V3LoadU(x.linear), linearA, V3Mul(V3LoadU(x.angular), angularA));
    const Vec3V speedB = V3MulAdd(V3LoadU(y.linear), linearB, V3Mul(V3LoadU(y.angular), angularB));
    const FloatV speed = V3SumElems(V3Add(speedA, speedB));
    const FloatV scale = source.m_spring ? FOne() : reciprocal;
    const FloatV velocityMultiplier = FMul(scale, FLoad(float(row.velocityMultiplier)));
    const FloatV constant = FMul(scale, FAdd(bias, target));
    const FloatV old = FLoad(float(row.impulse));
    const FloatV next = FClamp(FAdd(old, FScaleAdd(velocityMultiplier, speed, constant)),
        FLoad(float(row.source.m_minImpulse)), FLoad(float(row.source.m_maxImpulse)));
    const FloatV impulse = FSub(next, old);
    float applied;
    FStore(next, &applied);
    if (row.reportResiduals)
    {
        float multiplier;
        FStore(velocityMultiplier, &multiplier);
        row.recordResidual(positionIteration,applied-row.impulse,multiplier);
    }
    row.impulse = applied;
    if (activeA)
    {
        V3StoreU(V3ScaleAdd(projectedLinearA, FMul(impulse, massA), V3LoadU(x.linear)), a.native.linear);
        V3StoreU(V3ScaleAdd(angularA, FMul(impulse, scaleA), V3LoadU(x.angular)), a.native.angular);
    }
    if (activeB)
    {
        V3StoreU(V3ScaleAdd(projectedLinearB, FMul(impulse, massB), V3LoadU(y.linear)), b.native.linear);
        V3StoreU(V3ScaleAdd(angularB, FMul(impulse, scaleB), V3LoadU(y.angular)), b.native.angular);
    }
}
void solveRow(PreparedRow& r,const btAlignedObjectArray<PreparedRow>& rows,
    btAlignedObjectArray<BodyState>& bodies,
    btScalar elapsed,bool positionIteration)
{
    BodyState& a=bodies[r.bodyA];BodyState& b=bodies[r.bodyB];
    if(!(isDynamic(a)&&a.body->isActive())&&!(isDynamic(b)&&b.body->isActive()))return;
    const btPhysXTgs1DRow& s=r.source;
    const btVector3 ra=a.body->getCenterOfMassTransform().getBasis()*
        (a.initial.getBasis().transpose()*r.initialRA);
    const btVector3 rb=b.body->getCenterOfMassTransform().getBasis()*
        (b.initial.getBasis().transpose()*r.initialRB);
    btVector3 aa=r.angularOffsetA+ra.cross(s.m_linearA);
    btVector3 ab=r.angularOffsetB+rb.cross(s.m_linearB);
    btScalar orthogonalBasisError=0;
    if(!r.disablePreprocessing&&s.m_solveHint>=BT_TGS_HINT_EQUALITY&&!s.m_angular)
    {
        // DyTGSContactPrep.cpp re-orthogonalizes the changing angular part
        // of linear equality Jacobians against rotational locked axes.
        for(int i=0;i<rows.size();++i)
        {
            const PreparedRow& basis=rows[i];
            if(basis.owner!=r.owner||!basis.source.m_angular||
               basis.source.m_solveHint!=BT_TGS_HINT_EQUALITY)continue;
            const btVector3& ba=basis.source.m_angularA;
            const btVector3& bb=basis.source.m_angularB;
            btScalar denominator=0,numerator=0;
            if(isDynamic(a))
            {
                const btVector3 weighted=a.inverseInertia*ba;
                denominator+=basis.angularScaleA*ba.dot(weighted);
                numerator+=r.angularScaleA*aa.dot(weighted);
            }
            if(isDynamic(b))
            {
                const btVector3 weighted=b.inverseInertia*bb;
                denominator+=basis.angularScaleB*bb.dot(weighted);
                numerator+=r.angularScaleB*ab.dot(weighted);
            }
            if(denominator<=basis.minResponseThreshold)continue;
            const btScalar projection=numerator/denominator;
            aa-=projection*ba;
            ab-=projection*bb;
            orthogonalBasisError+=projection*(basis.source.m_geometricError+
                ba.dot(a.deltaAngular)+bb.dot(b.deltaAngular));
        }
    }
    const btScalar unit=response(a,b,r,s.m_linearA,aa,s.m_linearB,ab);
    if(unit<=0&&!s.m_spring){ if(r.reportResiduals) r.recordResidual(positionIteration,0,0); return; }
    btScalar bias=0;
    if(positionIteration||s.m_keepBias)
    {
        btScalar motion=s.m_linearA.dot(a.deltaLinear+ra-r.initialRA)+
            s.m_linearB.dot(b.deltaLinear+rb-r.initialRB);
        if(s.m_angular)motion+=aa.dot(a.deltaAngular)+ab.dot(b.deltaAngular);
        if(!s.m_spring)motion-=r.targetVelocity*elapsed;
        bias=btClamped(r.initialBias+r.biasScale*(motion-orthogonalBasisError),
            (s.m_solveHint&1)?-SIMD_INFINITY:-r.maxBias,r.maxBias);
    }
    const btScalar speed=projectedVelocity(a,s.m_linearA,aa)+
        projectedVelocity(b,s.m_linearB,ab);
    const btScalar update=s.m_spring?
        (positionIteration?bias+r.targetVelocity+r.velocityMultiplier*speed:btScalar(0)):
        (bias+r.targetVelocity+r.velocityMultiplier*speed)/unit;
    const btScalar next=btClamped(r.impulse+update,s.m_minImpulse,s.m_maxImpulse);
    const btScalar delta=next-r.impulse;r.impulse=next;
    if(r.reportResiduals) r.recordResidual(positionIteration,delta,s.m_spring?r.velocityMultiplier:r.velocityMultiplier/unit);
    apply(a,s.m_linearA,aa,r.linearScaleA,r.angularScaleA,delta);
    apply(b,s.m_linearB,ab,r.linearScaleB,r.angularScaleB,delta);
}
btConstraintStatus appendRigidRows(btAlignedObjectArray<PreparedRow>& rows, btAlignedObjectArray<BodyState>& bodies,
    btTypedConstraint* owner, const btPhysXTgsJointRows& source, btScalar dt, btScalar h,
    btScalar lengthScale, btScalar erp, bool native)
{
    const int first=rows.size();
    const int a=findBody(bodies,&owner->getRigidBodyA());
    const int b=findBody(bodies,&owner->getRigidBodyB());
    bodies[a].tgsOwned=true;bodies[b].tgsOwned=true;
    for(int j=0;j<source.m_rows.size();++j)
    {
        PreparedRow r;r.owner=owner;r.index=j;r.bodyA=a;r.bodyB=b;
        r.source=source.m_rows[j];
        r.reportResiduals=source.m_reportResiduals;
        if(r.source.m_driveLimitIsForce){r.source.m_minImpulse*=dt;r.source.m_maxImpulse*=dt;}
        r.disablePreprocessing=owner->getPhysXTgsSettings().m_disablePreprocessing;
        r.minResponseThreshold=owner->getPhysXTgsSettings().m_minResponseThreshold;
        r.initialRA=(r.source.m_hasAnchors?r.source.m_anchorA:source.m_anchorA)-bodies[a].initial.getOrigin();
        r.initialRB=(r.source.m_hasAnchors?r.source.m_anchorB:source.m_anchorB)-bodies[b].initial.getOrigin();
        r.linearScaleA=source.m_linearMassScaleA;r.linearScaleB=source.m_linearMassScaleB;
        r.angularScaleA=source.m_angularMassScaleA;r.angularScaleB=source.m_angularMassScaleB;
        rows.push_back(r);
    }
    sortRows(rows,first);
    preprocessRows(rows,first,bodies);
    for(int j=first;j<rows.size();++j)
    {
        PreparedRow& row=rows[j];
        row.angularOffsetA=row.source.m_angular?row.source.m_angularA:btVector3(0,0,0);
        row.angularOffsetB=row.source.m_angular?row.source.m_angularB:btVector3(0,0,0);
        if(!prepareRow(row,bodies,dt,h,
            lengthScale,erp,native))
        return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid TGS backend row",row.index);
    }
    return btConstraintStatus();
}

btPhysXTgsFeedback rigidFeedback(const btAlignedObjectArray<PreparedRow>& rows,
    btTypedConstraint* owner, const btPhysXTgsJointRows& input, btScalar dt)
{
    btPhysXTgsFeedback feedback;
    for(int k=0;k<rows.size();++k)if(rows[k].owner==owner)
    {
        feedback.m_residual.add(rows[k].residual);
        if(!rows[k].source.m_outputForce)continue;
        const PreparedRow& r=rows[k];const btPhysXTgs1DRow& v=r.source;
        const btVector3 aa=r.angularOffsetA+r.initialRA.cross(v.m_linearA);
        const btVector3 ab=r.angularOffsetB+r.initialRB.cross(v.m_linearB);
        feedback.m_forceA+=v.m_linearA*(r.impulse/dt);feedback.m_forceB+=v.m_linearB*(r.impulse/dt);
        feedback.m_torqueA+=aa*(r.impulse/dt);feedback.m_torqueB+=ab*(r.impulse/dt);
        feedback.m_linearImpulse+=v.m_linearA*r.impulse;
        feedback.m_angularImpulse+=(r.angularOffsetA+v.m_linearA.cross(r.initialRA))*r.impulse;
    }
    btPhysXFinishJointFeedback(feedback, input.m_body0WorldOffset, input.m_breakForce, input.m_breakTorque, dt);
    return feedback;
}
}


}
void btPhysXTgsDynamicsWorld::solveSingleStep(btScalar dt)
{
    m_tgsStatus=btConstraintStatus();m_preparedRowCount=0;
    m_bulletJointRowCount=0;m_bulletContactRowCount=0;m_interleavedIterationCount=0;
    m_contactRouting.beginStep();
    bool hasTgsJoints=false;
    for(int i=0;i<m_constraints.size();++i)
        if(m_constraints[i]->isEnabled() &&
           (i<m_backendChoices.size() && m_backendChoices[i].constraint==m_constraints[i] ? m_backendChoices[i].backend : getConstraintBackend(m_constraints[i]))==BT_CONSTRAINT_BACKEND_PHYSX_TGS)
        {hasTgsJoints=true;break;}
    auto& cpu=m_contactRouting.m_cpu;
    if(auto* call=d6s::active){
        if(call->world && call->world!=this)d6s::reject(D6S_ROUTE);
        call->world=this;
        ++call->info.substeps;
        call->blocks.clear();
        call->gyroCap=getSolverInfo().m_maxGyroscopicForce;
    }
    auto* cross=btTwo::get(this);
    if(cross && !cross->interleaved)cross=nullptr;
    if(cross && (cpu.enabled() || !hasTgsJoints || m_contactRouting.hasRequests()))
        btHook::fail("interleaved phases require ordinary rigid TGS joints without contact routing");
    if(!cross && btTwo::get(this)) {
        if(cpu.enabled() || hasTgsJoints || m_contactRouting.hasRequests())
            btHook::fail("strict phase driver does not own TGS motion");
        const btScalar timeStep=dt;
    {
	

	if (0 != m_internalPreTickCallback)
	{
		(*m_internalPreTickCallback)(this, timeStep);
	}

	///apply gravity, predict motion
	predictUnconstraintMotion(timeStep);

	btDispatcherInfo& dispatchInfo = getDispatchInfo();

	dispatchInfo.m_timeStep = timeStep;
	dispatchInfo.m_stepCount = 0;
	dispatchInfo.m_debugDraw = getDebugDrawer();

	createPredictiveContacts(timeStep);

	///perform collision detection
	performDiscreteCollisionDetection();

	calculateSimulationIslands();

	getSolverInfo().m_timeStep = timeStep;

	///solve contact and other joint constraints
	        if(auto* paired=btTwo::get(this)){
            if(paired->solver!=getConstraintSolver() || !btHook::forWorld(this) ||
               (!paired->native && getDispatcher()->getNumManifolds()!=0))
                btHook::fail("strict SI requires its paired solver and contact policy");
            // Preflight the entire world, including changed topology in a
            // user callback, before the first SI island can write back.
            if(!paired->preflight() || (paired->native && getSolverInfo().m_minimumSolverBatchSize!=1))
                btHook::fail("phase pairing or topology changed");
            if(paired->native)checkContactGroups(*this,*paired,getSolverInfo());
            // Decide before any SI load/seed is formed. Even a native joint
            // with a currently inactive limit owns its dynamic endpoint.
            if(paired->continuous && paired->native){
                for(int k=0;k<m_constraints.size();++k){
                    auto* j=m_constraints[k];
                    if(!j->isEnabled() || paired->owners.count(j))continue;
                    for(auto* b:{&j->getRigidBodyA(),&j->getRigidBodyB()}){
                        auto it=paired->cuts.find(b);
                        if(it!=paired->cuts.end())it->second.bytes=sizeof(btScalar);
                    }
                }
            }
            const auto& settings=getSolverInfo();
            if(settings.m_splitImpulse || (settings.m_solverMode&(SOLVER_USE_WARMSTARTING|SOLVER_RANDMIZE_ORDER)))
                btHook::fail("incompatible SI policy");
        }
        btDiscreteDynamicsWorld::solveConstraints(getSolverInfo());
        auto* paired=btTwo::get(this);
        if(paired){
            for(auto& f:paired->stage)f(false);
            for(auto& kv:paired->motion){
                auto* b=kv.first;auto& m=kv.second;
                m.finalLinear=b->getLinearVelocity();m.finalAngular=b->getAngularVelocity();
                b->setLinearVelocity(m.linear);b->setAngularVelocity(m.angular);
            }
            auto restore=[&](bool ok){
                for(auto& kv:paired->motion){
                    auto* b=kv.first;auto& m=kv.second;
                    b->setLinearVelocity(m.finalLinear);b->setAngularVelocity(m.finalAngular);
                    m.integrated=ok;
                }
            };
            try {
#ifdef BT_USE_DOUBLE_PRECISION
                const bool grid=paired->spatial==2;
                bool needsSource=grid;
                if(paired->continuous && !paired->contacts)
                    for(const auto& item:paired->cuts)if(item.second.bytes==4){needsSource=true;break;}
                if(needsSource){
                    // Integrate each active dynamic body once, before actions,
                    // callbacks and the existing end-of-step cache capture.
                    // Stage source transforms to reject invalid input before
                    // committing any source pose. CCD is host-owned.
                    btAlignedObjectArray<btRigidBody*> hostBodies;
                    btAlignedObjectArray<btRigidBody*> sourceBodies;
                    btAlignedObjectArray<btTransform> predictions;
                    for(int i=0;i<m_nonStaticRigidBodies.size();++i){
                        auto* b=m_nonStaticRigidBodies[i];
                        if(!b->isActive() || b->isStaticOrKinematicObject() ||
                           (!grid && btTwo::width(*paired,b)!=4) || !paired->motion.count(b) ||
                           (grid && !paired->cuts.count(b))){
                            hostBodies.push_back(b);continue;
                        }
                        if(b->getCcdMotionThreshold()!=0)btHook::fail("FP32 endpoint must not bypass CCD");
                        if(grid){
                            btTransform pred;
                            b->predictIntegratedTransform(dt,pred);
                            for(int axis=0;axis<3;++axis){
                                const float p=float(b->getCenterOfMassPosition()[axis]);
                                const float u=float(b->getLinearVelocity()[axis]);
                                volatile float delta=u*float(dt);
                                const float end=p+delta;
                                if(!std::isfinite(end))btHook::fail("invalid GRID32 predictor");
                                pred.getOrigin()[axis]=end;
                            }
                            sourceBodies.push_back(b);predictions.push_back(pred);
                            continue;
                        }
                        double state[12],velocity[6],out[12];
                        btTwo::copyPose(state,b->getCenterOfMassTransform());
                        for(int j=0;j<3;++j){
                            velocity[j]=b->getLinearVelocity()[j];
                            velocity[j+3]=b->getAngularVelocity()[j];
                        }
                        if(!btTwo::d6vAdvance32(state,velocity,dt,out))btHook::fail("invalid source transform");
                        sourceBodies.push_back(b);
                        predictions.push_back(btTransform(btMatrix3x3(out[3],out[4],out[5],out[6],out[7],
                            out[8],out[9],out[10],out[11]),btVector3(out[0],out[1],out[2])));
                    }
                    if(!sourceBodies.size())integrateTransforms(dt);
                    else{
                        for(int i=0;i<sourceBodies.size();++i){
                            sourceBodies[i]->setHitFraction(1);
                            sourceBodies[i]->proceedToTransform(predictions[i]);
                        }
                        integrateRigidBodyTransforms(hostBodies,dt);
                    }
                }else
#endif
                integrateTransforms(dt);
            }
            catch(...){restore(false);throw;}
            restore(true);
        }else integrateTransforms(dt);


	///CallbackTriggers();

	///integrate transforms



	///update vehicle simulation
	updateActions(timeStep);

	updateActivationState(timeStep);

	if (0 != m_internalTickCallback)
	{
		(*m_internalTickCallback)(this, timeStep);
	}
    for(auto& f:paired->stage)f(true);
    return;
    }
    }
    if(!cpu.enabled()&&!hasTgsJoints&&!m_contactRouting.hasRequests())
    {
        btDiscreteDynamicsWorld::internalSingleStepSimulation(dt);
        return;
    }
    if (!btHook::current && !cross && !btModeOne::group && !btRowDetail::Scope::head() &&
        !d6s::active && !d6lr::current && !btTwo::protectedWorld &&
        !m_internalPreTickCallback && btIdle::ordinary(m_constraints)) {
        D6HC_MARK(0);
        auto plainStep=[&]() {
    if(m_internalPreTickCallback)(*m_internalPreTickCallback)(this,dt);
    btConstraintValueArray<btPhysXTgsJointRows> inputs;
    btAlignedObjectArray<btTypedConstraint*> owners;
    owners.reserve(m_constraints.size());
    const int* orderIndex=d6order::Scope::select(this,m_constraints,d6order::Scope::Stage::mixed);
    for(int slot=0;slot<m_constraints.size();++slot)
    {
        const int i=orderIndex ? orderIndex[slot] : slot;
        btTypedConstraint* owner=m_constraints[i];
        if(!owner->isEnabled()||owner->isPhysXBroken()||(i<m_backendChoices.size() && m_backendChoices[i].constraint==owner ? m_backendChoices[i].backend : getConstraintBackend(owner))!=BT_CONSTRAINT_BACKEND_PHYSX_TGS)continue;
        btPhysXTgsJointRows input;
        input.m_nativeFloatArithmetic = m_nativeFloatArithmetic;
        if(!owner->getPhysXTgsJointRows(input))
        {m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"constraint has no valid TGS row adapter",i);return;}
        for(int j=0;j<input.m_rows.size();++j)
        {
            const btPhysXTgs1DRow& row=input.m_rows[j];
            if(!btPhysXTgsValidJointRow(row)){m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid TGS row contract",j);return;}
        }
        input.m_reportResiduals=m_lifecycle.isSolverResidualReportingEnabled();
        inputs.push_back(input);owners.push_back(owner);
    }
    btAlignedObjectArray<btIdleKernel::BodyState> bodies;
    bodies.reserve(m_nonStaticRigidBodies.size());
    for(int i=0;i<m_nonStaticRigidBodies.size();++i)
    {
        btRigidBody* body=m_nonStaticRigidBodies[i];
        btIdleKernel::findBody(bodies,body);
    }
    const auto wakeIslands=[&]() {
        // Kinematics do not merge islands. A moving joint endpoint must wake its
        // dynamic partner before the ordinary Bullet island wake propagation.
        for(int i=0;i<m_constraints.size();++i)if(m_constraints[i]->isEnabled())
        {
            btRigidBody* endpoints[2]={&m_constraints[i]->getRigidBodyA(),&m_constraints[i]->getRigidBodyB()};
            for(int k=0;k<2;++k)if(endpoints[k]->isKinematicObject()&&endpoints[k]->isActive()&&
                (endpoints[k]->getLinearVelocity().length2()>0||endpoints[k]->getAngularVelocity().length2()>0))
                endpoints[1-k]->activate();
        }
        getSimulationIslandManager()->buildIslands(getDispatcher(),this);
    };
    const auto detect=[&]() {
        predictUnconstraintMotion(dt);
        getDispatchInfo().m_timeStep=dt;
        getDispatchInfo().m_stepCount=0;
        getDispatchInfo().m_debugDraw=getDebugDrawer();
        createPredictiveContacts(dt);
        performDiscreteCollisionDetection();
        calculateSimulationIslands();
    };
    if (cpu.enabled())
    {
        detect();
        wakeIslands();
        cpu.plan(m_positionIterations,m_velocityIterations,m_maxLinearVelocity,m_maxAngularVelocity);
    }
    // A native batch needs the current contact edges before computing its dt.
    btAlignedObjectArray<btIdleKernel::PreparedRow> rows;
    int reserveRows=0;
    for(int i=0;i<inputs.size();++i){
        const int n=inputs[i].m_rows.size();
        if(n>INT_MAX-reserveRows){reserveRows=0;break;}
        reserveRows+=n;
    }
    if(reserveRows)rows.reserve(reserveRows);
    int positions = m_positionIterations, velocities = m_velocityIterations;
    std::vector<int> offsets;
    if (!cpu.enabled())
        for (int i = 0; i < bodies.size(); ++i)
            if (btIdleKernel::isDynamic(bodies[i])) bodies[i].body->getPhysXTgsRigidBodySettings().includeIterations(positions, velocities);
    const btPhysXTgsStep step(dt,positions,velocities);
    const btScalar h=step.m_positionDt;
    const float nativeDt = float(dt);
    const float nativeH = nativeDt / float(positions);
    const btScalar bias = m_customBiasCoefficient ? m_biasCoefficient : btScalar(2) / btSqrt(btScalar(positions));
    if (m_nativeFloatArithmetic && (!std::isfinite(nativeDt) || !(nativeH > 0.f)))
    {m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"time step exceeds native float arithmetic");return;}
    for(int i=0;i<owners.size();++i)
    {
        btTypedConstraint* owner=owners[i];
        const btPhysXTgsJointRows& source=inputs[i];
        const auto local=cpu.step(&owner->getRigidBodyA(),&owner->getRigidBodyB(),step);
        const btScalar localBias=cpu.enabled() && !m_customBiasCoefficient ? btScalar(2)/btSqrt(btScalar(local.m_positions)) : bias;
        const btScalar localH=m_nativeFloatArithmetic ? btScalar(nativeDt/float(local.m_positions)) : local.m_positionDt;
        if (cpu.enabled()) offsets.push_back(rows.size());
        m_tgsStatus = btIdleKernel::appendRigidRows(rows, bodies, owner, source, dt, localH,
            m_lengthScale, localBias*btScalar(.5), m_nativeFloatArithmetic);
        if (cpu.enabled() && rows.size()>offsets.back())
            cpu.task(&owner->getRigidBodyA(),&owner->getRigidBodyB(),i,false);
        if (!m_tgsStatus.isOk()) return;
    }
    m_preparedRowCount=rows.size();
    // CPU TGS assigns dynamic pairs before attached static/kinematic rows.
    btAlignedObjectArray<int> solveOrder;
    solveOrder.reserve(rows.size());
    for (int i = 0; i < rows.size(); ++i)
        if (btIdleKernel::isDynamic(bodies[rows[i].bodyA]) && btIdleKernel::isDynamic(bodies[rows[i].bodyB]))
            solveOrder.push_back(i);
    for (int i = 0; i < rows.size(); ++i)
        if (!btIdleKernel::isDynamic(bodies[rows[i].bodyA]) || !btIdleKernel::isDynamic(bodies[rows[i].bodyB]))
            solveOrder.push_back(i);
    if (cpu.enabled()) offsets.push_back(rows.size());
    else detect();
    if (!cpu.enabled() && !hasTgsJoints && !m_contactRouting.hasRequestedManifold())
    {
        getSolverInfo().m_timeStep = dt;
        btDiscreteDynamicsWorld::solveConstraints(getSolverInfo());
        integrateTransforms(dt);
        m_tgsStatus = m_contactRouting.solveSceneCcd(dt);
        if (!m_tgsStatus.isOk()) return;
        updateActions(dt);
        updateActivationState(dt);
        if (m_internalTickCallback) (*m_internalTickCallback)(this, dt);
        return;
    }
    if (!cpu.enabled()) wakeIslands();
    // TGS-owned bodies use PhysX-style unconstrained velocity preparation.
    // SI still owns preparation for Bullet-only bodies. Save/clear forces here
    // so the shared SI bridge cannot integrate the same force a second time.
    for(int i=0;i<bodies.size();++i)if(!cpu.enabled()&&bodies[i].tgsOwned&&btIdleKernel::isDynamic(bodies[i])&&bodies[i].body->isActive())
    {
        btIdleKernel::BodyState& state=bodies[i];btRigidBody* body=state.body;
        state.savedForce=body->getTotalForce();state.savedTorque=body->getTotalTorque();state.savedFlags=body->getFlags();
        const btPhysXTgsRigidBodySettings& settings = body->getPhysXTgsRigidBodySettings();
        const btScalar maxLinear = settings.m_maxLinearVelocity < 0 ? m_maxLinearVelocity : settings.m_maxLinearVelocity;
        const btScalar maxAngular = settings.m_maxAngularVelocity < 0 ? m_maxAngularVelocity : settings.m_maxAngularVelocity;
        // Managed actors already have per-body limits, damping, gravity and
        // loads applied by refreshRuntime, even after a contact woke them.
        if (body->getPhysXRuntime().enabled()) continue;
        if (m_nativeFloatArithmetic)
        {
            using btPhysXTgsNativeMath::vector;
            body->setLinearVelocity(vector(btIdleKernel::prepareNativeVelocity(state.initialLinear * state.linearMask,
                state.savedForce * body->getInvMass() * state.linearMask, body->getLinearDamping(), maxLinear, nativeDt)));
            body->setAngularVelocity(vector(btIdleKernel::prepareNativeVelocity(state.initialAngular * state.angularMask,
                state.inverseInertia * state.savedTorque, body->getAngularDamping(), maxAngular, nativeDt)));
        }
        else
        {
            btVector3 linear=(state.initialLinear+state.savedForce*(body->getInvMass()*dt))*btMax(btScalar(0),btScalar(1)-body->getLinearDamping()*dt);
            btVector3 angular=(state.initialAngular+state.inverseInertia*state.savedTorque*dt)*btMax(btScalar(0),btScalar(1)-body->getAngularDamping()*dt);
            body->setLinearVelocity(btPhysXTgsLimitVelocity(linear * state.linearMask, maxLinear));
            body->setAngularVelocity(btPhysXTgsLimitVelocity(angular * state.angularMask, maxAngular));
        }
        body->clearForces();
        body->setFlags(state.savedFlags&~(BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT|BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD|BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY));
    }
    btAlignedObjectArray<btCollisionObject*> collisionBodies;
    collisionBodies.reserve(getNumCollisionObjects());
    for(int i=0;i<getNumCollisionObjects();++i)
    {
        btCollisionObject* object=getCollisionObjectArray()[i];
        if(object->isStaticOrKinematicObject()||object->isActive())collisionBodies.push_back(object);
    }
    btAlignedObjectArray<btPersistentManifold*> manifolds;
    for(int i=0;i<getDispatcher()->getNumManifolds();++i)
    {
        btPersistentManifold* manifold=getDispatcher()->getManifoldByIndexInternal(i);
        const btCollisionObject* a=manifold->getBody0();const btCollisionObject* b=manifold->getBody1();
        if (getDispatcher()->needsResponse(a, b) &&
            ((!a->isStaticOrKinematicObject() && a->isActive()) || (!b->isStaticOrKinematicObject() && b->isActive())))
            manifolds.push_back(manifold);
    }
    btAlignedObjectArray<btTypedConstraint*> bulletConstraints;
    bulletConstraints.reserve(m_constraints.size()-owners.size());
    for(int slot=0;slot<m_constraints.size();++slot)
    {
        const int i=orderIndex ? orderIndex[slot] : slot;
        if((i<m_backendChoices.size() && m_backendChoices[i].constraint==m_constraints[i] ? m_backendChoices[i].backend : getConstraintBackend(m_constraints[i]))==BT_CONSTRAINT_BACKEND_BULLET)
            bulletConstraints.push_back(m_constraints[i]);
    }

    getSolverInfo().m_timeStep=dt;
    btPhysXTgsBulletSolver bullet(m_contactRouting, step);
    bullet.begin(collisionBodies,manifolds,bulletConstraints,getSolverInfo(),getDebugDrawer());
    m_bulletJointRowCount=bullet.jointRowCount();
    m_bulletContactRowCount=bullet.contactRowCount();
    for(int i=0;i<bodies.size();++i)if(!cpu.enabled()&&bodies[i].tgsOwned&&btIdleKernel::isDynamic(bodies[i])&&bodies[i].body->isActive())
    {btIdleKernel::BodyState& state=bodies[i];state.body->setFlags(state.savedFlags);state.body->applyCentralForce(state.savedForce);state.body->applyTorque(state.savedTorque);}
    bullet.publishVelocities();

    if (m_nativeFloatArithmetic)
        for (int i = 0; i < bodies.size(); ++i)
            if (bodies[i].tgsOwned)
                bodies[i].native.initialize(*bodies[i].body, btIdleKernel::isDynamic(bodies[i]));
    if (!cpu.enabled())
        for(int i=0;i<rows.size();++i)
            btIdleKernel::prepareRow(rows[i],bodies,dt,m_nativeFloatArithmetic ? btScalar(nativeH) : h,
                m_lengthScale,bias*btScalar(.5),m_nativeFloatArithmetic);
    const int bulletIterations=bullet.iterationCount(getSolverInfo());
    const bool hasTgsContacts=m_contactRouting.getPreparedNormalRowCount()>0;
    const bool exchangeVelocities = !m_nativeFloatArithmetic || hasTgsContacts || m_bulletJointRowCount || m_bulletContactRowCount;
    const int tgsIterations = (hasTgsJoints || hasTgsContacts) ? step.m_iterations : 0;
    const int totalIterations=btMax(bulletIterations,tgsIterations);
    auto* coupledStats=d6block::Scope::active(this);
    float nativeElapsed = 0.f;
    if (cpu.enabled())
    {
        cpu.partition();
        std::vector<float> elapsed(owners.size(),0.f);
        auto& pool=bullet.pool();
        m_contactRouting.seedSolverVelocities(pool);
        for (int it=0; it<btMax(cpu.m_iterations,bulletIterations); ++it)
        {
            cpu.applyForces(pool,it);
            if (it<bulletIterations)
                bullet.iteratePlain(it,collisionBodies,manifolds,bulletConstraints,getSolverInfo(),getDebugDrawer());
            if (it>=cpu.m_iterations) continue;
            if (it<bulletIterations && (m_bulletJointRowCount || m_bulletContactRowCount) && (rows.size() || hasTgsContacts))
                ++m_interleavedIterationCount;
            auto solve=[&](int id,const btPhysXTgsStep& local)->btConstraintStatus
            {
                const btIdleKernel::PreparedRow& first=rows[offsets[id]];
                const int ends[]={first.bodyA,first.bodyB};
                btPhysXTgsRigidBody* working[2]={nullptr,nullptr};
                for (int side=0; side<2; ++side)
                {
                    btIdleKernel::BodyState& state=bodies[ends[side]];
                    if (!btIdleKernel::isDynamic(state)) continue;
                    int index=state.body->getWorldArrayIndex();
                    if (index<0 || index>=m_contactRouting.m_bodyIndices.size() || m_contactRouting.m_bodyIndices[index]<0)
                        return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME,"missing CPU joint endpoint",id);
                    working[side]=m_contactRouting.m_bodies[m_contactRouting.m_bodyIndices[index]].rigid();
                    const auto v=working[side]->getState();
                    state.body->setLinearVelocity(v.m_linearVelocity);
                    state.body->setAngularVelocity(v.m_angularVelocity);
                    state.deltaLinear=v.m_pose.getOrigin()-state.initial.getOrigin();
                    state.deltaAngular=working[side]->getIntegratedAngularMotion();
                    if (m_nativeFloatArithmetic)
                    {
                        using namespace btPhysXTgsNativeMath;
                        state.native.importVelocity(*state.body);
                        state.native.deltaLinear=vector(state.deltaLinear);
                        state.native.deltaAngular=vector(working[side]->getIntegratedScaledAngularMotion());
                        state.native.deltaRotation=rotation(v.m_pose.getRotation())*state.native.initialRotation.getConjugate();
                    }
                }
                const bool position=local.isPositionIteration(it);
                for (int i=offsets[id]; i<offsets[id+1]; ++i)
                {
                    if (m_nativeFloatArithmetic) btIdleKernel::solveNativeRow(rows[i],rows,bodies,elapsed[id],position);
                    else btIdleKernel::solveRow(rows[i],rows,bodies,local.elapsedPositionTime(it),position);
                }
                if (position) elapsed[id]+=nativeDt/float(local.m_positions);
                for (int side=0; side<2; ++side)
                {
                    if (!working[side]) continue;
                    btIdleKernel::BodyState& state=bodies[ends[side]];
                    if (m_nativeFloatArithmetic) state.native.publishVelocity(*state.body);
                    const auto status=working[side]->setVelocities(state.body->getLinearVelocity(),state.body->getAngularVelocity());
                    if (!status.isOk()) return status;
                }
                return btConstraintStatus();
            };
            m_tgsStatus=m_contactRouting.runCpuIteration(pool,it,solve,{});
            if (!m_tgsStatus.isOk()) break;
        }
    }
    else for(int iteration=0;iteration<totalIterations;++iteration)
    {
        if(coupledStats && iteration<bulletIterations && iteration<tgsIterations){
            if(!iteration)++coupledStats->steps;
            if(step.isPositionIteration(iteration))++coupledStats->positionVisits;
            else ++coupledStats->velocityVisits;
        }
        if(iteration<bulletIterations && exchangeVelocities)
        {
            if(coupledStats && !iteration && tgsIterations && rows.size() && m_bulletJointRowCount &&
               !m_nativeFloatArithmetic && !m_bulletContactRowCount && !hasTgsContacts &&
               !manifolds.size() && bullet.scalarRows() && !getSolverInfo().m_solverMode) {
                    d6block::FirstVisit visit;
                    bool valid=true;
                    if(valid)visit.prepare(*coupledStats,bullet.jointPool(),rows,bodies,solveOrder,bullet.pool(),iteration!=0);
                    bullet.iteratePlain(iteration,collisionBodies,manifolds,bulletConstraints,
                getSolverInfo(),getDebugDrawer());
            } else bullet.iteratePlain(iteration,collisionBodies,manifolds,bulletConstraints,
                getSolverInfo(),getDebugDrawer());
            bullet.publishVelocities();
        }
        if (m_nativeFloatArithmetic && exchangeVelocities)
            for (int i = 0; i < bodies.size(); ++i)
                if (bodies[i].tgsOwned && btIdleKernel::isDynamic(bodies[i]) && bodies[i].body->isActive())
                    bodies[i].native.importVelocity(*bodies[i].body);
        if((m_bulletJointRowCount>0 || m_bulletContactRowCount>0) &&
           (rows.size()>0 || hasTgsContacts) && iteration<bulletIterations &&
           iteration<tgsIterations)
            ++m_interleavedIterationCount;
        if (iteration < tgsIterations)
        {
            const bool position = step.isPositionIteration(iteration);
            const btScalar elapsed=step.elapsedPositionTime(iteration);
            if (m_nativeFloatArithmetic)
            {
                for (int i = 0; i < solveOrder.size(); ++i)
                    btIdleKernel::solveNativeRow(rows[solveOrder[i]], rows, bodies, nativeElapsed, position);
                for (int i = 0; i < bodies.size(); ++i)
                    if (bodies[i].tgsOwned && btIdleKernel::isDynamic(bodies[i]) && bodies[i].body->isActive())
                        bodies[i].native.publishVelocity(*bodies[i].body);
                if (position) nativeElapsed += nativeH;
            }
            else
                for (int i = 0; i < solveOrder.size(); ++i)
                    btIdleKernel::solveRow(rows[solveOrder[i]],rows,bodies,elapsed,position);
            if (rows.size() && exchangeVelocities) bullet.importVelocitiesAndTransforms();
            if (hasTgsContacts)
            {
                bullet.solveTgsContacts();
                bullet.publishVelocities();
                if (position) bullet.advanceTgsContacts();
                if (m_nativeFloatArithmetic)
                    for (int i = 0; i < bodies.size(); ++i)
                        if (bodies[i].tgsOwned && btIdleKernel::isDynamic(bodies[i]) && bodies[i].body->isActive())
                            bodies[i].native.importVelocity(*bodies[i].body);
            }
            if (position && hasTgsJoints)
            {
                for (int i=0;i<bodies.size();++i) if (btIdleKernel::isDynamic(bodies[i]) && bodies[i].body->isActive())
                {
                    btIdleKernel::BodyState& state=bodies[i];
                    const bool advancedByContact = hasTgsContacts && m_contactRouting.advanced(state.body);
                    if (m_nativeFloatArithmetic && state.tgsOwned)
                    {
                        if (advancedByContact)
                        {
                            using namespace btPhysXTgsNativeMath;
                            btIdleKernel::NativeBodyState& native = state.native;
                            native.position = vector(state.body->getCenterOfMassPosition());
                            native.deltaLinear = native.position - vector(state.initial.getOrigin());
                            native.deltaRotation = rotation(state.body->getCenterOfMassRotation()) * native.initialRotation.getConjugate();
                            native.deltaAngular += native.angular * nativeH;
                        }
                        else
                            state.native.advance(*state.body, nativeH);
                        continue;
                    }
                    if (!advancedByContact)
                    {
                        btVector3 velocity = state.body->getLinearVelocity();
                        btVector3 angular = state.body->getAngularVelocity();
                        for (int axis=0;axis<3;++axis)
                        {
                            if (state.body->getLinearFactor()[axis]==0) velocity[axis]=0;
                            if (state.body->getAngularFactor()[axis]==0) angular[axis]=0;
                        }
                        state.body->setLinearVelocity(velocity);
                        state.body->setAngularVelocity(angular);
                        const btVector3 position = state.body->getCenterOfMassPosition() + velocity * h;
                        const btQuaternion rotation = btPhysXTgsAdvanceRotation(
                            state.body->getCenterOfMassRotation(), angular, h);
                        state.body->setCenterOfMassPose(position, rotation);
                    }
                    state.deltaLinear=state.body->getCenterOfMassPosition()-state.initial.getOrigin();
                    state.deltaAngular+=state.body->getAngularVelocity()*h;
                }
                if (exchangeVelocities) bullet.importVelocitiesAndTransforms();
            }
        }
    }
    if (!cpu.enabled() && m_nativeFloatArithmetic && !exchangeVelocities)
        bullet.importVelocitiesAndTransforms();
    bullet.finish(collisionBodies,getSolverInfo());
    m_contactRouting.finish();
    if (!m_tgsStatus.isOk()) return;
    if (!cpu.enabled() && m_nativeFloatArithmetic)
        for (int i = 0; i < bodies.size(); ++i)
            if (bodies[i].tgsOwned && btIdleKernel::isDynamic(bodies[i]) && bodies[i].body->isActive())
                bodies[i].native.publishVelocity(*bodies[i].body);
    if (!hasTgsJoints || cpu.enabled())
    {
        btAlignedObjectArray<btRigidBody*> bulletBodies;
        if (m_contactRouting.collectUnadvanced(m_nonStaticRigidBodies, bulletBodies))
            integrateRigidBodyTransforms(bulletBodies, dt);
        else
            integrateTransforms(dt);
    }
    for(int i=0;i<owners.size();++i)
    {
        btTypedConstraint* owner=owners[i];const btPhysXTgsJointRows& input=inputs[i];
        const btPhysXTgsFeedback feedback = btIdleKernel::rigidFeedback(rows, owner, input, dt);
        cpu.includeJoint(feedback.m_residual,cpu.step(&owner->getRigidBodyA(),&owner->getRigidBodyB(),step));
        owner->onPhysXTgsFeedback(feedback);owner->onPhysXTgsStepComplete();
    }
    m_tgsStatus = m_contactRouting.solveSceneCcd(dt);
    if (!m_tgsStatus.isOk()) return;
    updateAabbs();
    updateActions(dt);
    updateActivationState(dt);
    if(m_internalTickCallback)(*m_internalTickCallback)(this,dt);
        };
        plainStep();
        return;
    }
    D6HC_MARK(1);
    if(m_internalPreTickCallback)(*m_internalPreTickCallback)(this,dt);
    if(cross && !cross->preflight())btHook::fail("changed interleaved topology");
    btConstraintValueArray<btPhysXTgsJointRows> inputs;
    btAlignedObjectArray<btTypedConstraint*> owners;
    const int* orderIndex=d6order::Scope::select(this,m_constraints,d6order::Scope::Stage::mixed);
    for(int slot=0;slot<m_constraints.size();++slot)
    {
        const int i=orderIndex ? orderIndex[slot] : slot;
        btTypedConstraint* owner=m_constraints[i];
        if(!owner->isEnabled()||owner->isPhysXBroken()||(i<m_backendChoices.size() && m_backendChoices[i].constraint==owner ? m_backendChoices[i].backend : getConstraintBackend(owner))!=BT_CONSTRAINT_BACKEND_PHYSX_TGS)continue;
        btPhysXTgsJointRows input;
        input.m_nativeFloatArithmetic = m_nativeFloatArithmetic;
        if(!owner->getPhysXTgsJointRows(input))
        {m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"constraint has no valid TGS row adapter",i);return;}
        for(int j=0;j<input.m_rows.size();++j)
        {
            const btPhysXTgs1DRow& row=input.m_rows[j];
            if(!btPhysXTgsValidJointRow(row)){m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid TGS row contract",j);return;}
        }
        input.m_reportResiduals=m_lifecycle.isSolverResidualReportingEnabled();
        inputs.push_back(input);owners.push_back(owner);
    }
    btAlignedObjectArray<BodyState> bodies;
    for(int i=0;i<m_nonStaticRigidBodies.size();++i)
    {
        btRigidBody* body=m_nonStaticRigidBodies[i];
        findBody(bodies,body);
    }
    const auto wakeIslands=[&]() {
        // Kinematics do not merge islands. A moving joint endpoint must wake its
        // dynamic partner before the ordinary Bullet island wake propagation.
        for(int i=0;i<m_constraints.size();++i)if(m_constraints[i]->isEnabled())
        {
            btRigidBody* endpoints[2]={&m_constraints[i]->getRigidBodyA(),&m_constraints[i]->getRigidBodyB()};
            for(int k=0;k<2;++k)if(endpoints[k]->isKinematicObject()&&endpoints[k]->isActive()&&
                (endpoints[k]->getLinearVelocity().length2()>0||endpoints[k]->getAngularVelocity().length2()>0))
                endpoints[1-k]->activate();
        }
        getSimulationIslandManager()->buildIslands(getDispatcher(),this);
    };
    const auto detect=[&]() {
        predictUnconstraintMotion(dt);
        getDispatchInfo().m_timeStep=dt;
        getDispatchInfo().m_stepCount=0;
        getDispatchInfo().m_debugDraw=getDebugDrawer();
        createPredictiveContacts(dt);
        performDiscreteCollisionDetection();
        calculateSimulationIslands();
    };
    if (cpu.enabled())
    {
        detect();
        wakeIslands();
        cpu.plan(m_positionIterations,m_velocityIterations,m_maxLinearVelocity,m_maxAngularVelocity);
    }
    // A native batch needs the current contact edges before computing its dt.
    btAlignedObjectArray<PreparedRow> rows;
    int positions = m_positionIterations, velocities = m_velocityIterations;
    std::vector<int> offsets;
    if (!cpu.enabled())
        for (int i = 0; i < bodies.size(); ++i)
            if (isDynamic(bodies[i])) bodies[i].body->getPhysXTgsRigidBodySettings().includeIterations(positions, velocities);
    const btPhysXTgsStep step(dt,positions,velocities);
    const btScalar h=step.m_positionDt;
    const float nativeDt = float(dt);
    const float nativeH = nativeDt / float(positions);
    const btScalar bias = m_customBiasCoefficient ? m_biasCoefficient : btScalar(2) / btSqrt(btScalar(positions));
    if (m_nativeFloatArithmetic && (!std::isfinite(nativeDt) || !(nativeH > 0.f)))
    {m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"time step exceeds native float arithmetic");return;}
    for(int i=0;i<owners.size();++i)
    {
        btTypedConstraint* owner=owners[i];
        const btPhysXTgsJointRows& source=inputs[i];
        const auto local=cpu.step(&owner->getRigidBodyA(),&owner->getRigidBodyB(),step);
        const btScalar localBias=cpu.enabled() && !m_customBiasCoefficient ? btScalar(2)/btSqrt(btScalar(local.m_positions)) : bias;
        const btScalar localH=m_nativeFloatArithmetic ? btScalar(nativeDt/float(local.m_positions)) : local.m_positionDt;
        if (cpu.enabled()) offsets.push_back(rows.size());
        m_tgsStatus = appendRigidRows(rows, bodies, owner, source, dt, localH,
            m_lengthScale, localBias*btScalar(.5), m_nativeFloatArithmetic);
        if(auto* ext=dynamic_cast<btBackendPreparation*>(owner))
            for(int j=0;j<source.m_rows.size();++j)if(auto* q=ext->prepared1D(j)) {
                q->cache.positions=local.m_positions;
                q->cache.velocities=local.m_iterations-local.m_positions;
                q->cache.cpu=cpu.enabled();q->cache.native=m_nativeFloatArithmetic;
                auto* group=dynamic_cast<btProgramSource*>(owner);
                q->cache.groupScaled=group && group->groupScaled1D();
            }
        if (cpu.enabled() && rows.size()>offsets.back())
            cpu.task(&owner->getRigidBodyA(),&owner->getRigidBodyB(),i,false);
        if (!m_tgsStatus.isOk()) return;
    }
    m_preparedRowCount=rows.size();
    // CPU TGS assigns dynamic pairs before attached static/kinematic rows.
    btAlignedObjectArray<int> solveOrder;
    solveOrder.reserve(rows.size());
    for (int i = 0; i < rows.size(); ++i)
        if (isDynamic(bodies[rows[i].bodyA]) && isDynamic(bodies[rows[i].bodyB]))
            solveOrder.push_back(i);
    for (int i = 0; i < rows.size(); ++i)
        if (!isDynamic(bodies[rows[i].bodyA]) || !isDynamic(bodies[rows[i].bodyB]))
            solveOrder.push_back(i);
    if (cpu.enabled()) offsets.push_back(rows.size());
    else detect();
    if (!cpu.enabled() && !hasTgsJoints && !m_contactRouting.hasRequestedManifold())
    {
        getSolverInfo().m_timeStep = dt;
        btDiscreteDynamicsWorld::solveConstraints(getSolverInfo());
        integrateTransforms(dt);
        m_tgsStatus = m_contactRouting.solveSceneCcd(dt);
        if (!m_tgsStatus.isOk()) return;
        updateActions(dt);
        updateActivationState(dt);
        if (m_internalTickCallback) (*m_internalTickCallback)(this, dt);
        return;
    }
    btAlignedObjectArray<BodyState::Retained> retained;
    if(cross){
        if(!btHook::forWorld(this) || !cross->preflight() || cpu.enabled() ||
           m_contactRouting.hasRequests() || !rows.size() ||
           (!cross->single && (step.m_positions!=cross->positions || step.m_iterations<=step.m_positions)))
            btHook::fail("effective phase budget or interleaved policy mismatch");
        btContactSolverInfo pairInfo=getSolverInfo();
        pairInfo.m_timeStep=dt;
        checkContactGroups(*this,*cross,pairInfo);
        if(cross->restart){
            retained.resize(bodies.size());
            for(int j=0;j<bodies.size();++j)if(bodies[j].tgsOwned)bodies[j].retained=&retained[j];
        }
    }
    if (!cpu.enabled()) wakeIslands();
    btContactSolverInfo localSI;
    if(cross){
        localSI=getSolverInfo();
        localSI.m_numIterations=cross->positions+cross->velocities;
        localSI.m_timeStep=dt;
        localSI.m_leastSquaresResidualThreshold=-1;
    }
    const auto& siInfo=cross?localSI:getSolverInfo();
    struct LoadGuard {
        btAlignedObjectArray<BodyState>& states;
        explicit LoadGuard(btAlignedObjectArray<BodyState>& s):states(s){}
        void restore(){
            for(int i=0;i<states.size();++i){
                auto& s=states[i];
                if(!s.loadsHeld)continue;
                s.body->setFlags(s.savedFlags);
                s.body->applyCentralForce(s.savedForce);s.body->applyTorque(s.savedTorque);
                s.loadsHeld=false;
            }
        }
        ~LoadGuard(){restore();}
    } loads(bodies);
    // TGS-owned bodies use PhysX-style unconstrained velocity preparation.
    // SI still owns preparation for Bullet-only bodies. Save/clear forces here
    // so the shared SI bridge cannot integrate the same force a second time.
    for(int i=0;i<bodies.size();++i)if(!cpu.enabled()&&bodies[i].tgsOwned&&isDynamic(bodies[i])&&bodies[i].body->isActive())
    {
        BodyState& state=bodies[i];btRigidBody* body=state.body;
        state.savedForce=body->getTotalForce();state.savedTorque=body->getTotalTorque();state.savedFlags=body->getFlags();
        const btPhysXTgsRigidBodySettings& settings = body->getPhysXTgsRigidBodySettings();
        const btScalar maxLinear = settings.m_maxLinearVelocity < 0 ? m_maxLinearVelocity : settings.m_maxLinearVelocity;
        const btScalar maxAngular = settings.m_maxAngularVelocity < 0 ? m_maxAngularVelocity : settings.m_maxAngularVelocity;
        // Managed actors already have per-body limits, damping, gravity and
        // loads applied by refreshRuntime, even after a contact woke them.
        if (body->getPhysXRuntime().enabled()) continue;
        btVector3 gyroBase=state.initialAngular;
        if(d6s::enabled(D6S_GYRO))
            gyroBase+=d6s::active->gyro(*body,dt,siInfo.m_maxGyroscopicForce);
        if (m_nativeFloatArithmetic)
        {
            using btPhysXTgsNativeMath::vector;
            body->setLinearVelocity(vector(prepareNativeVelocity(state.initialLinear * state.linearMask,
                state.savedForce * body->getInvMass() * state.linearMask, body->getLinearDamping(), maxLinear, nativeDt)));
            body->setAngularVelocity(vector(prepareNativeVelocity(gyroBase * state.angularMask,
                state.inverseInertia * state.savedTorque, body->getAngularDamping(), maxAngular, nativeDt)));
        }
        else
        {
            btVector3 linear=(state.initialLinear+state.savedForce*(body->getInvMass()*dt))*btMax(btScalar(0),btScalar(1)-body->getLinearDamping()*dt);
            btVector3 angular=(gyroBase+state.inverseInertia*state.savedTorque*dt)*btMax(btScalar(0),btScalar(1)-body->getAngularDamping()*dt);
            body->setLinearVelocity(btPhysXTgsLimitVelocity(linear * state.linearMask, maxLinear));
            body->setAngularVelocity(btPhysXTgsLimitVelocity(angular * state.angularMask, maxAngular));
        }
        body->clearForces();state.loadsHeld=true;
        body->setFlags(state.savedFlags&~(BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT|BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD|BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY));
    }
    btAlignedObjectArray<btCollisionObject*> collisionBodies;
    for(int i=0;i<getNumCollisionObjects();++i)
    {
        btCollisionObject* object=getCollisionObjectArray()[i];
        if(object->isStaticOrKinematicObject()||object->isActive())collisionBodies.push_back(object);
    }
    btAlignedObjectArray<btPersistentManifold*> manifolds;
    for(int i=0;i<getDispatcher()->getNumManifolds();++i)
    {
        btPersistentManifold* manifold=getDispatcher()->getManifoldByIndexInternal(i);
        const btCollisionObject* a=manifold->getBody0();const btCollisionObject* b=manifold->getBody1();
        if (getDispatcher()->needsResponse(a, b) &&
            ((!a->isStaticOrKinematicObject() && a->isActive()) || (!b->isStaticOrKinematicObject() && b->isActive())))
            manifolds.push_back(manifold);
    }
    btAlignedObjectArray<btTypedConstraint*> bulletConstraints;
    for(int slot=0;slot<m_constraints.size();++slot)
    {
        const int i=orderIndex ? orderIndex[slot] : slot;
        if((i<m_backendChoices.size() && m_backendChoices[i].constraint==m_constraints[i] ? m_backendChoices[i].backend : getConstraintBackend(m_constraints[i]))==BT_CONSTRAINT_BACKEND_BULLET)
            bulletConstraints.push_back(m_constraints[i]);
    }

    getSolverInfo().m_timeStep=dt;
    btPhysXTgsBulletSolver bullet(m_contactRouting, step);
    btHook::Run* siRun=btHook::forWorld(this);
    if (siRun){siRun->solver=&bullet;siRun->mixed=true;}
    btModeOne::Island shared(cross,bulletConstraints.size()?&bulletConstraints[0]:nullptr,bulletConstraints.size());
    if(cross && btModeOne::group!=cross)btHook::fail("no enabled D6 in interleaved group");
    bullet.begin(collisionBodies,manifolds,bulletConstraints,siInfo,getDebugDrawer());
    m_bulletJointRowCount=bullet.jointRowCount();
    m_bulletContactRowCount=bullet.contactRowCount();
    loads.restore();
    // All shared forces and gyro flags are restored before a callback can refuse.
    if(siRun) {
        siRun->cpu=cpu.enabled();
        siRun->boundary=step.m_positions;
        siRun->scaled=false;
        for(int i=0;i<bulletConstraints.size() && !siRun->scaled;++i){
            auto* p=dynamic_cast<btProgramSource*>(bulletConstraints[i]);
            siRun->scaled=p && bulletConstraints[i]->isEnabled() && p->groupScaled1D();
        }
        for(int i=0;i<rows.size();++i)if(auto* q=rows[i].projection)
            q->cache.mixed=m_bulletJointRowCount || m_bulletContactRowCount;
    }
    if(siRun){
        if(cross && siRun->scaled && (cross->restart || cross->warm) &&
           !(cross->warm && cross->allowScaled) && !(cross->contacts && cross->restart && !cross->warm))btHook::fail("unsupported interleaved response policy");
        btModeOne::Neighbours scope(bulletConstraints.size()?&bulletConstraints[0]:nullptr,
            bulletConstraints.size(),manifolds.size()?&manifolds[0]:nullptr,manifolds.size());
        scope.keys.push_back(uintptr_t(step.m_positions));
        scope.keys.push_back(uintptr_t(step.m_iterations));
        scope.keys.push_back(uintptr_t(m_nativeFloatArithmetic));
        for(int i=0;i<owners.size();++i){
            scope.keys.push_back(reinterpret_cast<uintptr_t>(owners[i]));
            scope.keys.push_back(reinterpret_cast<uintptr_t>(&owners[i]->getRigidBodyA()));
            scope.keys.push_back(reinterpret_cast<uintptr_t>(&owners[i]->getRigidBodyB()));
            scope.keys.push_back(uintptr_t(inputs[i].m_rows.size()));
        }
        bullet.notifyPrepared(siInfo);
        if(cross)bullet.slots=btModeOne::bindRows(cross,siRun,bullet.jointPool(),siInfo);
    }
    bullet.publishVelocities();

    if (m_nativeFloatArithmetic)
        for (int i = 0; i < bodies.size(); ++i)
            if (bodies[i].tgsOwned)
                bodies[i].native.initialize(*bodies[i].body, isDynamic(bodies[i]));
    if (!cpu.enabled())
        for(int i=0;i<rows.size();++i)
            prepareRow(rows[i],bodies,dt,m_nativeFloatArithmetic ? btScalar(nativeH) : h,
                m_lengthScale,bias*btScalar(.5),m_nativeFloatArithmetic);
    const bool tgsHooks=btHook::forWorld(this) && rows.size();
    // TGS samples are requested during TgsBatch construction, *after* the
    // SI prepared event. Do not reuse its temporary callback lifetime.
    btTwo::LayoutRef tgsLayout;
    if(tgsHooks){
        bool watch=false;
        for(int i=0;i<rows.size();++i){
            auto* q=rows[i].projection;
            if(q && q->cache.supply){watch=true;break;}
        }
        if(watch){
            auto layout=std::make_shared<btTwo::TgsLayout>();
            auto& members=layout->members;
            auto& schedule=layout->schedule;
            auto& settings=layout->settings;
            auto identify=[&](const btTypedConstraint* joint){
                members.push_back(reinterpret_cast<uintptr_t>(joint));
                members.push_back(uintptr_t(joint->getConstraintType()));
                members.push_back(reinterpret_cast<uintptr_t>(&joint->getRigidBodyA()));
                members.push_back(reinterpret_cast<uintptr_t>(&joint->getRigidBodyB()));
            };
            members.push_back(uintptr_t(owners.size()));
            for(int i=0;i<owners.size();++i){
                auto* owner=owners[i];
                identify(owner);
                members.push_back(uintptr_t(inputs[i].m_rows.size()));
                // Preserve the CPU component budget, including per-body overrides.
                const auto local=cpu.step(&owner->getRigidBodyA(),&owner->getRigidBodyB(),step);
                schedule.push_back(local.m_positions);
                schedule.push_back(local.m_iterations);
            }
            settings={m_lengthScale,bias,m_maxLinearVelocity,m_maxAngularVelocity};
            members.push_back(uintptr_t(m_bulletJointRowCount));
            members.push_back(uintptr_t(m_bulletContactRowCount));
            if(m_bulletJointRowCount || m_bulletContactRowCount){
                schedule.push_back(bullet.iterationCount(siInfo));
                schedule.push_back(siInfo.m_splitImpulse?1:0);
                settings.push_back(siInfo.m_erp);
                settings.push_back(siInfo.m_globalCfm);
                // Count the rows actually prepared, including per-row overrides.
                const auto& pool=bullet.jointPool();
                for(int i=0;i<pool.size();++i){
                    identify(static_cast<const btTypedConstraint*>(pool[i].m_originalContactPoint));
                    schedule.push_back(pool[i].m_overrideNumSolverIterations);
                }
                for(int i=0;i<manifolds.size();++i)if(manifolds[i]->getNumContacts()){
                    members.push_back(reinterpret_cast<uintptr_t>(manifolds[i]->getBody0()));
                    members.push_back(reinterpret_cast<uintptr_t>(manifolds[i]->getBody1()));
                    members.push_back(uintptr_t(manifolds[i]->getNumContacts()));
                }
            }
            // Follow actual prepared contact blocks. A request with no rows
            // must not change the D6 cache topology on its own.
            members.push_back(uintptr_t(bullet.sliding().size()));
            members.push_back(uintptr_t(bullet.rolling().size()));
            members.push_back(uintptr_t(m_contactRouting.getPreparedNormalRowCount()));
            members.push_back(uintptr_t(m_contactRouting.getPreparedFrictionRowCount()));
            members.push_back(uintptr_t(m_contactRouting.getPreparedTorsionalRowCount()));
            for(int i=0;i<m_contactRouting.m_blocks.size();++i){
                auto& block=m_contactRouting.m_blocks[i];
                if(!block.m_manifold || !block.m_solver.getImpulses().size())continue;
                for(int j=0;j<2;++j)members.push_back(reinterpret_cast<uintptr_t>(block.m_objects[j]));
                members.push_back(uintptr_t(block.m_solver.getImpulses().size()));
                members.push_back(uintptr_t(block.m_solver.getFrictionImpulses().size()));
                members.push_back(uintptr_t(block.m_solver.getTorsionalImpulses().size()));
            }
            tgsLayout=std::move(layout);
        }
    }
    std::vector<std::unique_ptr<TgsBatch>> cpuWatches;
    TgsBatch* tgsWatch=nullptr;
    if (tgsHooks && !cpu.enabled())
    {
        btTwo::TgsWindow window(this,tgsLayout);
        cpuWatches.emplace_back(new TgsBatch(rows,bodies,0,rows.size(),dt,m_nativeFloatArithmetic));
        tgsWatch=cpuWatches.front().get();
        seedTgsBatches(cpuWatches,bullet.pool(),m_nativeFloatArithmetic);
    }
    const int bulletIterations=bullet.iterationCount(siInfo);
    if(cross)btTwo::start(*cross,bullet.pool());
    const bool hasTgsContacts=m_contactRouting.getPreparedNormalRowCount()>0;
    const bool exchangeVelocities = !m_nativeFloatArithmetic || hasTgsContacts || m_bulletJointRowCount || m_bulletContactRowCount;
    const int tgsIterations = (hasTgsJoints || hasTgsContacts) ? step.m_iterations : 0;
    const int totalIterations=btMax(bulletIterations,tgsIterations);
    auto* coupledStats=d6block::Scope::active(this);
    float nativeElapsed = 0.f;
    if (cpu.enabled())
    {
        cpu.partition();
        std::vector<float> elapsed(owners.size(),0.f);
        auto& pool=bullet.pool();
        m_contactRouting.seedSolverVelocities(pool);
        if (tgsHooks)
        {
            btTwo::TgsWindow window(this,tgsLayout);
            cpuWatches.resize(owners.size());
            for (int i=0;i<owners.size();++i)
                if (offsets[i]!=offsets[i+1])
                    cpuWatches[i].reset(new TgsBatch(rows,bodies,offsets[i],offsets[i+1],dt,m_nativeFloatArithmetic,&pool));
            seedTgsBatches(cpuWatches,pool,m_nativeFloatArithmetic);
        }
        for (int it=0; it<btMax(cpu.m_iterations,bulletIterations); ++it)
        {
            cpu.applyForces(pool,it);
            if (siRun) siRun->siPhase=step.isPositionIteration(it)?BT_HOOK_POSITION:BT_HOOK_VELOCITY;
            if (it<bulletIterations)
                bullet.iterate(it,collisionBodies,manifolds,bulletConstraints,getSolverInfo(),getDebugDrawer());
            if (it>=cpu.m_iterations) continue;
            if (it<bulletIterations && (m_bulletJointRowCount || m_bulletContactRowCount) && (rows.size() || hasTgsContacts))
                ++m_interleavedIterationCount;
            auto solve=[&](int id,const btPhysXTgsStep& local)->btConstraintStatus
            {
                const PreparedRow& first=rows[offsets[id]];
                const int ends[]={first.bodyA,first.bodyB};
                btPhysXTgsRigidBody* working[2]={nullptr,nullptr};
                for (int side=0; side<2; ++side)
                {
                    BodyState& state=bodies[ends[side]];
                    if (!isDynamic(state)) continue;
                    int index=state.body->getWorldArrayIndex();
                    if (index<0 || index>=m_contactRouting.m_bodyIndices.size() || m_contactRouting.m_bodyIndices[index]<0)
                        return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME,"missing CPU joint endpoint",id);
                    working[side]=m_contactRouting.m_bodies[m_contactRouting.m_bodyIndices[index]].rigid();
                    const auto v=working[side]->getState();
                    state.body->setLinearVelocity(v.m_linearVelocity);
                    state.body->setAngularVelocity(v.m_angularVelocity);
                    state.deltaLinear=v.m_pose.getOrigin()-state.initial.getOrigin();
                    state.deltaAngular=working[side]->getIntegratedAngularMotion();
                    if (m_nativeFloatArithmetic)
                    {
                        using namespace btPhysXTgsNativeMath;
                        state.native.importVelocity(*state.body);
                        state.native.deltaLinear=vector(state.deltaLinear);
                        state.native.deltaAngular=vector(working[side]->getIntegratedScaledAngularMotion());
                        state.native.deltaRotation=rotation(v.m_pose.getRotation())*state.native.initialRotation.getConjugate();
                    }
                }
                const bool position=local.isPositionIteration(it);
                TgsBatch* localWatch=tgsHooks?cpuWatches[id].get():nullptr;
                if (localWatch)
                    localWatch->before(it,position,m_nativeFloatArithmetic?btScalar(elapsed[id]):local.elapsedPositionTime(it));
                for (int i=offsets[id]; i<offsets[id+1]; ++i)
                {
                    if (localWatch) localWatch->visit(i,TgsCustom);
                    else if (m_nativeFloatArithmetic) solveNativeRow(rows[i],rows,bodies,elapsed[id],position);
                    else solveRow(rows[i],rows,bodies,local.elapsedPositionTime(it),position);
                }
                if (localWatch) localWatch->batch.after();
                if (position) elapsed[id]+=nativeDt/float(local.m_positions);
                for (int side=0; side<2; ++side)
                {
                    if (!working[side]) continue;
                    BodyState& state=bodies[ends[side]];
                    if (m_nativeFloatArithmetic) state.native.publishVelocity(*state.body);
                    const auto status=working[side]->setVelocities(state.body->getLinearVelocity(),state.body->getAngularVelocity());
                    if (!status.isOk()) return status;
                }
                return btConstraintStatus();
            };
            m_tgsStatus=m_contactRouting.runCpuIteration(pool,it,solve,{});
            if (!m_tgsStatus.isOk()) break;
        }
    }
    else for(int iteration=0;iteration<totalIterations;++iteration)
    {
        if(coupledStats && iteration<bulletIterations && iteration<tgsIterations){
            if(!iteration)++coupledStats->steps;
            if(step.isPositionIteration(iteration))++coupledStats->positionVisits;
            else ++coupledStats->velocityVisits;
        }
        if(iteration<bulletIterations && exchangeVelocities)
        {
            if(cross && !cross->single && iteration==cross->positions)
                enterVelocity(*cross,bullet,bodies,m_nativeFloatArithmetic);
            if(siRun)siRun->siPhase=(cross && cross->single)?BT_HOOK_SINGLE:
                (step.isPositionIteration(iteration)?BT_HOOK_POSITION:BT_HOOK_VELOCITY);
            if(coupledStats && (!iteration || (cross && !cross->single && cross->restart && iteration==cross->positions)) && tgsIterations && rows.size() && m_bulletJointRowCount &&
               !m_nativeFloatArithmetic && !m_bulletContactRowCount && !hasTgsContacts &&
               !manifolds.size() && bullet.scalarRows() && !getSolverInfo().m_solverMode) {
                    d6block::FirstVisit visit;
                    bool valid=true;
                    if(cross && cross->warm)valid=false;
                    if(siRun){
                        if(siRun->scaled)valid=false;
                        for(const auto& r:siRun->si.rows)if(r.custom || r.seeded)valid=false;
                    }
                    if(tgsWatch)for(const auto& r:tgsWatch->batch.rows)if(r.custom || r.seeded)valid=false;
                    if(valid)visit.prepare(*coupledStats,bullet.jointPool(),rows,bodies,solveOrder,bullet.pool(),iteration!=0);
                    bullet.iterate(iteration,collisionBodies,manifolds,bulletConstraints,siInfo,getDebugDrawer());
            } else bullet.iterate(iteration,collisionBodies,manifolds,bulletConstraints,siInfo,getDebugDrawer());
            bullet.publishVelocities();
        }
        if (m_nativeFloatArithmetic && exchangeVelocities)
            for (int i = 0; i < bodies.size(); ++i)
                if (bodies[i].tgsOwned && isDynamic(bodies[i]) && bodies[i].body->isActive())
                    bodies[i].native.importVelocity(*bodies[i].body);
        if((m_bulletJointRowCount>0 || m_bulletContactRowCount>0) &&
           (rows.size()>0 || hasTgsContacts) && iteration<bulletIterations &&
           iteration<tgsIterations)
            ++m_interleavedIterationCount;
        if (iteration < tgsIterations)
        {
            const bool position = step.isPositionIteration(iteration);
            const btScalar elapsed=step.elapsedPositionTime(iteration);
            if (tgsWatch) tgsWatch->before(iteration,position,m_nativeFloatArithmetic?btScalar(nativeElapsed):elapsed);
            if (m_nativeFloatArithmetic)
            {
                for (int i = 0; i < solveOrder.size(); ++i)
                    if (tgsWatch) tgsWatch->visit(solveOrder[i],TgsCustom);
                    else solveNativeRow(rows[solveOrder[i]], rows, bodies, nativeElapsed, position);
                for (int i = 0; i < bodies.size(); ++i)
                    if (bodies[i].tgsOwned && isDynamic(bodies[i]) && bodies[i].body->isActive())
                        bodies[i].native.publishVelocity(*bodies[i].body);
                if (position) nativeElapsed += nativeH;
            }
            else
                for (int i = 0; i < solveOrder.size(); ++i)
                    if (tgsWatch) tgsWatch->visit(solveOrder[i],TgsCustom);
                    else solveRow(rows[solveOrder[i]],rows,bodies,elapsed,position);
            if (tgsWatch) tgsWatch->batch.after();
            if (rows.size() && exchangeVelocities) bullet.importVelocitiesAndTransforms();
            if (hasTgsContacts)
            {
                bullet.solveTgsContacts();
                bullet.publishVelocities();
                if (position) bullet.advanceTgsContacts();
                if (m_nativeFloatArithmetic)
                    for (int i = 0; i < bodies.size(); ++i)
                        if (bodies[i].tgsOwned && isDynamic(bodies[i]) && bodies[i].body->isActive())
                            bodies[i].native.importVelocity(*bodies[i].body);
            }
            if (position && hasTgsJoints)
            {
                for (int i=0;i<bodies.size();++i) if (isDynamic(bodies[i]) && bodies[i].body->isActive())
                {
                    BodyState& state=bodies[i];
                    const bool advancedByContact = hasTgsContacts && m_contactRouting.advanced(state.body);
                    if (m_nativeFloatArithmetic && state.tgsOwned)
                    {
                        if (advancedByContact)
                        {
                            using namespace btPhysXTgsNativeMath;
                            NativeBodyState& native = state.native;
                            native.position = vector(state.body->getCenterOfMassPosition());
                            native.deltaLinear = native.position - vector(state.initial.getOrigin());
                            native.deltaRotation = rotation(state.body->getCenterOfMassRotation()) * native.initialRotation.getConjugate();
                            native.deltaAngular += native.angular * nativeH;
                        }
                        else
                            state.native.advance(*state.body, nativeH);
                        continue;
                    }
                    if (!advancedByContact)
                    {
                        btVector3 velocity = state.body->getLinearVelocity();
                        btVector3 angular = state.body->getAngularVelocity();
                        for (int axis=0;axis<3;++axis)
                        {
                            if (state.body->getLinearFactor()[axis]==0) velocity[axis]=0;
                            if (state.body->getAngularFactor()[axis]==0) angular[axis]=0;
                        }
                        state.body->setLinearVelocity(velocity);
                        state.body->setAngularVelocity(angular);
                        const btVector3 position = state.body->getCenterOfMassPosition() + velocity * h;
                        const btQuaternion rotation = btPhysXTgsAdvanceRotation(
                            state.body->getCenterOfMassRotation(), angular, h);
                        state.body->setCenterOfMassPose(position, rotation);
                    }
                    state.deltaLinear=state.body->getCenterOfMassPosition()-state.initial.getOrigin();
                    state.deltaAngular+=state.body->getAngularVelocity()*h;
                }
                if (exchangeVelocities) bullet.importVelocitiesAndTransforms();
                if(cross && iteration+1==step.m_positions){
                    for(int i=0;i<bodies.size();++i)if(isDynamic(bodies[i]) && bodies[i].body->isActive()){
                        auto* b=bodies[i].body;
                        auto& m=cross->motion[b];
                        m.linear=b->getLinearVelocity();m.angular=b->getAngularVelocity();
                        m.integrated=true;
                    }
                }
            }
        }
    }
    if (!cpu.enabled() && m_nativeFloatArithmetic && !exchangeVelocities)
        bullet.importVelocitiesAndTransforms();
    if (m_tgsStatus.isOk())
        for (const auto& observer:cpuWatches) if (observer)
        {
            if (cpu.enabled()) observer->published=&bullet.pool();
            observer->batch.writeback();
        }
    if(cross)btTwo::record(*cross,bullet.pool(),6);
    if(cross)for(auto& f:cross->stage)f(false);
    bullet.finish(collisionBodies,siInfo);
    m_contactRouting.finish();
    if (!m_tgsStatus.isOk()) return;
    if (!cpu.enabled() && m_nativeFloatArithmetic)
        for (int i = 0; i < bodies.size(); ++i)
            if (bodies[i].tgsOwned && isDynamic(bodies[i]) && bodies[i].body->isActive())
                bodies[i].native.publishVelocity(*bodies[i].body);
    if (!hasTgsJoints || cpu.enabled())
    {
        btAlignedObjectArray<btRigidBody*> bulletBodies;
        if (m_contactRouting.collectUnadvanced(m_nonStaticRigidBodies, bulletBodies))
            integrateRigidBodyTransforms(bulletBodies, dt);
        else
            integrateTransforms(dt);
    }
    for(int i=0;i<owners.size();++i)
    {
        btTypedConstraint* owner=owners[i];const btPhysXTgsJointRows& input=inputs[i];
        const btPhysXTgsFeedback feedback = rigidFeedback(rows, owner, input, dt);
        cpu.includeJoint(feedback.m_residual,cpu.step(&owner->getRigidBodyA(),&owner->getRigidBodyB(),step));
        owner->onPhysXTgsFeedback(feedback);owner->onPhysXTgsStepComplete();
    }
    m_tgsStatus = m_contactRouting.solveSceneCcd(dt);
    if (!m_tgsStatus.isOk()) return;
    if(cross)for(auto& kv:cross->motion){
        kv.second.finalLinear=kv.first->getLinearVelocity();
        kv.second.finalAngular=kv.first->getAngularVelocity();
    }
    updateAabbs();
    updateActions(dt);
    updateActivationState(dt);
    if(m_internalTickCallback)(*m_internalTickCallback)(this,dt);
    if(cross)for(auto& f:cross->stage)f(true);
}

void btPhysXTgsDynamicsWorld::performDiscreteCollisionDetection()
{
    m_contactRouting.performCollisionDetection();
    m_lifecycle.refreshRuntime();
}
