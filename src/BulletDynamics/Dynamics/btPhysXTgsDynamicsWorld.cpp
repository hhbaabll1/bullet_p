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
#include "btPhysXTgsNativeMath.h"
#include "btPhysXTgsStep.h"
#include "btPhysXTgsRigidJointBlock.h"
#include "BulletDynamics/ConstraintSolver/btPhysXJointTgsCommon.h"
#include "BulletDynamics/ConstraintSolver/btPhysXTgsJointRows.h"
#include "BulletDynamics/ConstraintSolver/btTypedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h"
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
class btPhysXTgsBulletSolver : public btSequentialImpulseConstraintSolver
{
    btPhysXContactRouting& m_contacts;
    const btPhysXTgsStep& m_tgsStep;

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
    void iterate(int iteration, btAlignedObjectArray<btCollisionObject*>& bodies,
        btAlignedObjectArray<btPersistentManifold*>& manifolds,
        btAlignedObjectArray<btTypedConstraint*>& constraints,
        const btContactSolverInfo& info, btIDebugDraw* debug)
    {
        solveSingleIteration(iteration, bodies.size() ? &bodies[0] : 0,
            bodies.size(), manifolds.size() ? &manifolds[0] : 0,
            manifolds.size(), constraints.size() ? &constraints[0] : 0,
            constraints.size(), info, debug);
    }
    int iterationCount(const btContactSolverInfo& info) const
    {
        return btMax(info.m_numIterations, m_maxOverrideNumSolverIterations);
    }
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
    for(int i=0;i<m_constraints.size();++i)if(m_constraints[i]->isEnabled()&&getConstraintBackend(m_constraints[i])==BT_CONSTRAINT_BACKEND_PHYSX_TGS)
    {
        if(!m_lifecycle.simulated(*m_constraints[i]) || m_constraints[i]->isPhysXBroken() || m_constraints[i]->getConstraintType()==PHYSX_CUSTOM_CONSTRAINT_TYPE) continue;
        btPhysXTgsJointRows check;
        check.m_nativeFloatArithmetic=m_nativeFloatArithmetic;
        if(!m_constraints[i]->getPhysXTgsJointRows(check))
        {m_tgsStatus=btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"constraint has no valid TGS row adapter",i);return -1;}
    }
    m_lifecycle.beginSimulation();
    const int result=btDiscreteDynamicsWorld::stepSimulation(dt,maxSubSteps,fixedDt);
    m_lifecycle.endSimulation();
    return m_tgsStatus.isOk()?result:-1;
}

void btPhysXTgsDynamicsWorld::internalSingleStepSimulation(btScalar dt)
{
    if(!m_tgsStatus.isOk()) return;
    m_contactRouting.beginSceneReports(m_lifecycle.m_substep);
    if(m_lifecycle.beginSubstep(dt)) solveSingleStep(dt);
    else m_tgsStatus=m_lifecycle.getStatus();
    m_contactRouting.finishSceneReports(m_tgsStatus, m_lifecycle);
}

void btPhysXTgsDynamicsWorld::solveSingleStep(btScalar dt)
{
    m_tgsStatus=btConstraintStatus();m_preparedRowCount=0;
    m_bulletJointRowCount=0;m_bulletContactRowCount=0;m_interleavedIterationCount=0;
    m_contactRouting.beginStep();
    bool hasTgsJoints=false;
    for(int i=0;i<m_constraints.size();++i)
        if(m_constraints[i]->isEnabled() &&
           getConstraintBackend(m_constraints[i])==BT_CONSTRAINT_BACKEND_PHYSX_TGS)
        {hasTgsJoints=true;break;}
    auto& cpu=m_contactRouting.m_cpu;
    if(!cpu.enabled()&&!hasTgsJoints&&!m_contactRouting.hasRequests())
    {
        btDiscreteDynamicsWorld::internalSingleStepSimulation(dt);
        return;
    }
    if(m_internalPreTickCallback)(*m_internalPreTickCallback)(this,dt);
    btConstraintValueArray<btPhysXTgsJointRows> inputs;
    btAlignedObjectArray<btTypedConstraint*> owners;
    for(int i=0;i<m_constraints.size();++i)
    {
        btTypedConstraint* owner=m_constraints[i];
        if(!owner->isEnabled()||owner->isPhysXBroken()||getConstraintBackend(owner)!=BT_CONSTRAINT_BACKEND_PHYSX_TGS)continue;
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
    if (!cpu.enabled()) wakeIslands();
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
        if (m_nativeFloatArithmetic)
        {
            using btPhysXTgsNativeMath::vector;
            body->setLinearVelocity(vector(prepareNativeVelocity(state.initialLinear * state.linearMask,
                state.savedForce * body->getInvMass() * state.linearMask, body->getLinearDamping(), maxLinear, nativeDt)));
            body->setAngularVelocity(vector(prepareNativeVelocity(state.initialAngular * state.angularMask,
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
    for(int i=0;i<m_constraints.size();++i)
        if(getConstraintBackend(m_constraints[i])==BT_CONSTRAINT_BACKEND_BULLET)
            bulletConstraints.push_back(m_constraints[i]);

    getSolverInfo().m_timeStep=dt;
    btPhysXTgsBulletSolver bullet(m_contactRouting, step);
    bullet.begin(collisionBodies,manifolds,bulletConstraints,getSolverInfo(),getDebugDrawer());
    m_bulletJointRowCount=bullet.jointRowCount();
    m_bulletContactRowCount=bullet.contactRowCount();
    for(int i=0;i<bodies.size();++i)if(!cpu.enabled()&&bodies[i].tgsOwned&&isDynamic(bodies[i])&&bodies[i].body->isActive())
    {BodyState& state=bodies[i];state.body->setFlags(state.savedFlags);state.body->applyCentralForce(state.savedForce);state.body->applyTorque(state.savedTorque);}
    bullet.publishVelocities();

    if (m_nativeFloatArithmetic)
        for (int i = 0; i < bodies.size(); ++i)
            if (bodies[i].tgsOwned)
                bodies[i].native.initialize(*bodies[i].body, isDynamic(bodies[i]));
    if (!cpu.enabled())
        for(int i=0;i<rows.size();++i)
            prepareRow(rows[i],bodies,dt,m_nativeFloatArithmetic ? btScalar(nativeH) : h,
                m_lengthScale,bias*btScalar(.5),m_nativeFloatArithmetic);
    const int bulletIterations=bullet.iterationCount(getSolverInfo());
    const bool hasTgsContacts=m_contactRouting.getPreparedNormalRowCount()>0;
    const bool exchangeVelocities = !m_nativeFloatArithmetic || hasTgsContacts || m_bulletJointRowCount || m_bulletContactRowCount;
    const int tgsIterations = (hasTgsJoints || hasTgsContacts) ? step.m_iterations : 0;
    const int totalIterations=btMax(bulletIterations,tgsIterations);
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
                for (int i=offsets[id]; i<offsets[id+1]; ++i)
                {
                    if (m_nativeFloatArithmetic) solveNativeRow(rows[i],rows,bodies,elapsed[id],position);
                    else solveRow(rows[i],rows,bodies,local.elapsedPositionTime(it),position);
                }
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
        if(iteration<bulletIterations && exchangeVelocities)
        {
            bullet.iterate(iteration,collisionBodies,manifolds,bulletConstraints,
                getSolverInfo(),getDebugDrawer());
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
            if (m_nativeFloatArithmetic)
            {
                for (int i = 0; i < solveOrder.size(); ++i)
                    solveNativeRow(rows[solveOrder[i]], rows, bodies, nativeElapsed, position);
                for (int i = 0; i < bodies.size(); ++i)
                    if (bodies[i].tgsOwned && isDynamic(bodies[i]) && bodies[i].body->isActive())
                        bodies[i].native.publishVelocity(*bodies[i].body);
                if (position) nativeElapsed += nativeH;
            }
            else
                for (int i = 0; i < solveOrder.size(); ++i)
                    solveRow(rows[solveOrder[i]],rows,bodies,elapsed,position);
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
    updateAabbs();
    updateActions(dt);
    updateActivationState(dt);
    if(m_internalTickCallback)(*m_internalTickCallback)(this,dt);
}

void btPhysXTgsDynamicsWorld::performDiscreteCollisionDetection()
{
    m_contactRouting.performCollisionDetection();
    m_lifecycle.refreshRuntime();
}
