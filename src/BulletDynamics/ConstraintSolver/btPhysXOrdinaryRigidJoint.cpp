/* Bullet extension, distributed under the Bullet zlib license. */
#include "btPhysXOrdinaryRigidJoint.h"
#include "btPhysXJointGeometry.h"
#include "btContactSolverInfo.h"
#include "btSolverBody.h"
#include "btSolverConstraint.h"
#include <limits>

namespace
{
btConstraintStatus invalid(const char* message)
{
    return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, message);
}

bool finite(const btVector3& value)
{
    return btConstraintScalarFinite(value.x()) && btConstraintScalarFinite(value.y()) &&
        btConstraintScalarFinite(value.z());
}
}

bool btPhysXOrdinaryRigidJoint::validFrame(const btConstraintLocalFrame& frame)
{
    if (frame.m_space < BT_CONSTRAINT_COM_FRAME || frame.m_space > BT_CONSTRAINT_WORLD_FRAME ||
        !finite(frame.m_transform.getOrigin())) return false;
    const btMatrix3x3& basis = frame.m_transform.getBasis();
    for (int i = 0; i < 3; ++i)
    {
        if (!finite(basis[i]) || btFabs(basis[i].length2() - 1) > btScalar(1e-4))
            return false;
        for (int j = 0; j < i; ++j)
            if (btFabs(basis[i].dot(basis[j])) > btScalar(1e-4)) return false;
    }
    return btFabs(basis.determinant() - 1) < btScalar(1e-4);
}

btConstraintStatus btPhysXOrdinaryRigidJoint::validateCommon(const btConstraintCommonParameters& c)
{
    if (!btConstraintScalarFinite(c.m_breakForce) || !btConstraintScalarFinite(c.m_breakTorque) ||
        c.m_breakForce < 0 || c.m_breakTorque < 0)
        return invalid("invalid ordinary joint break thresholds");
    for (int i = 0; i < 2; ++i)
        if (!btConstraintScalarFinite(c.m_inverseMassScale[i]) ||
            !btConstraintScalarFinite(c.m_inverseInertiaScale[i]) ||
            c.m_inverseMassScale[i] < 0 || c.m_inverseInertiaScale[i] < 0)
            return invalid("invalid ordinary joint inverse mass scale");
    return btConstraintStatus();
}

btConstraintStatus btPhysXOrdinaryRigidJoint::validateRigidDescription(const btConstraintDescription& d, bool allowReferences)
{
    if (!d.m_id || d.m_objects.size() != 2 || (!allowReferences && d.m_constraintReferences.size() != 0) ||
        d.m_objects[0] == d.m_objects[1] || !validFrame(d.m_frameA) || !validFrame(d.m_frameB))
        return invalid("invalid ordinary rigid joint description");
    for (int i = 0; i < 2; ++i)
    {
        const btConstraintObjectRef& ref = d.m_objects[i];
        if ((ref.m_domain != BT_CONSTRAINT_WORLD && ref.m_domain != BT_CONSTRAINT_RIGID_BODY) ||
            ref.m_link != -1 || ((ref.m_id == 0) != (ref.m_domain == BT_CONSTRAINT_WORLD)))
            return invalid("invalid ordinary rigid joint endpoint reference");
    }
    return validateCommon(d.m_common);
}

btPhysXOrdinaryRigidJoint::btPhysXOrdinaryRigidJoint(btTypedConstraintType type,
    btRigidBody& a, btRigidBody& b, const btTransform& frameA, const btTransform& frameB)
    : btTypedConstraint(type, a, b), m_linearImpulse(0, 0, 0),
      m_angularImpulse(0, 0, 0), m_broken(false)
{
    m_frames[0].m_transform = frameA;
    m_frames[1].m_transform = frameB;
    m_actorToCom[0].setIdentity();
    m_actorToCom[1].setIdentity();
    m_common.m_outputForce = true;
    onPhysXTgsFeedback(btPhysXTgsFeedback());
}

btTransform btPhysXOrdinaryRigidJoint::worldFrame(int endpoint) const
{
    const btRigidBody& body = endpoint == 0 ? getRigidBodyA() : getRigidBodyB();
    btConstraintCoordinateState state;
    state.m_comWorld = body.getCenterOfMassTransform();
    state.m_actorWorld = state.m_comWorld * m_actorToCom[endpoint];
    return btConstraintFrameToWorld(m_frames[endpoint], state);
}

void btPhysXOrdinaryRigidJoint::wakeEndpoints()
{
    if (m_common.m_autoWake)
    {
        getRigidBodyA().activate(true);
        getRigidBodyB().activate(true);
    }
}

btConstraintStatus btPhysXOrdinaryRigidJoint::setFrames(
    const btConstraintLocalFrame& a, const btConstraintLocalFrame& b)
{
    if (!validFrame(a) || !validFrame(b)) return invalid("invalid ordinary joint frames");
    m_frames[0] = a;
    m_frames[1] = b;
    wakeEndpoints();
    return m_status = btConstraintStatus();
}

btConstraintStatus btPhysXOrdinaryRigidJoint::setActorToCom(int endpoint, const btTransform& transform)
{
    btConstraintLocalFrame frame;
    frame.m_transform = transform;
    if (endpoint < 0 || endpoint > 1 || !validFrame(frame))
        return invalid("invalid ordinary joint actor-to-COM transform");
    m_actorToCom[endpoint] = transform;
    wakeEndpoints();
    return m_status = btConstraintStatus();
}

btConstraintStatus btPhysXOrdinaryRigidJoint::setCommonParameters(const btConstraintCommonParameters& common)
{
    const btConstraintStatus status = validateCommon(common);
    if (!status.isOk()) return status;
    m_common = common;
    wakeEndpoints();
    return m_status = btConstraintStatus();
}

void btPhysXOrdinaryRigidJoint::repair()
{
    m_broken = false;
    wakeEndpoints();
}

void btPhysXOrdinaryRigidJoint::resetPreparedRows()
{
    m_prepared.m_rows.clear();
    m_linearImpulse.setZero();
    m_angularImpulse.setZero();
    m_feedback.m_appliedForceBodyA.setZero();
    m_feedback.m_appliedForceBodyB.setZero();
    m_feedback.m_appliedTorqueBodyA.setZero();
    m_feedback.m_appliedTorqueBodyB.setZero();
    m_status = btConstraintStatus();
}

void btPhysXOrdinaryRigidJoint::prepareRows()
{
    resetPreparedRows();
    if (&getRigidBodyA() == &getRigidBodyB() || (getRigidBodyA().isStaticObject() && getRigidBodyB().isStaticObject()))
    {
        m_status = invalid("invalid ordinary joint endpoint pair");
        return;
    }

    btConstraintLocalFrame a, b;
    a.m_transform = worldFrame(0);
    b.m_transform = worldFrame(1);
    if (!validFrame(a) || !validFrame(b))
    {
        m_status = invalid("invalid ordinary joint geometry");
        return;
    }
    m_prepared.m_owner = this;
    m_prepared.m_anchorA = a.m_transform.getOrigin();
    m_prepared.m_anchorB = b.m_transform.getOrigin();
    m_prepared.m_body0WorldOffset = m_prepared.m_anchorB - getRigidBodyA().getCenterOfMassPosition();
    m_prepared.m_breakForce = m_common.m_breakForce;
    m_prepared.m_breakTorque = m_common.m_breakTorque;
    m_prepared.m_linearMassScaleA = m_common.m_inverseMassScale[0];
    m_prepared.m_linearMassScaleB = m_common.m_inverseMassScale[1];
    m_prepared.m_angularMassScaleA = m_common.m_inverseInertiaScale[0];
    m_prepared.m_angularMassScaleB = m_common.m_inverseInertiaScale[1];
    if (!isEnabled() || !m_common.m_enabled || m_broken) return;
    buildRows(a.m_transform, b.m_transform, m_prepared);

    for (int i = 0; i < m_prepared.m_rows.size(); ++i)
    {
        const btPhysXTgs1DRow& row = m_prepared.m_rows[i];
        if (!finite(row.m_linearA) || !finite(row.m_linearB) || !finite(row.m_angularA) ||
            !finite(row.m_angularB) || !btConstraintScalarFinite(row.m_geometricError))
        {
            m_prepared.m_rows.clear();
            m_status = invalid("non-finite ordinary joint row");
            return;
        }
    }
}

void btPhysXOrdinaryRigidJoint::getInfo1(btConstraintInfo1* info)
{
    prepareRows();
    info->m_numConstraintRows = m_prepared.m_rows.size();
    info->nub = 0;
}

bool btPhysXOrdinaryRigidJoint::getPhysXTgsJointRows(btPhysXTgsJointRows& rows)
{
    prepareRows();
    if (!m_status.isOk()) return false;
    rows = m_prepared;
    return true;
}

void btPhysXOrdinaryRigidJoint::getInfo2(btConstraintInfo2* info)
{
    for (int i = 0; i < m_prepared.m_rows.size(); ++i)
    {
        const btPhysXTgs1DRow& row = m_prepared.m_rows[i];
        const int offset = i * info->rowskip;
        for (int axis = 0; axis < 3; ++axis)
        {
            info->m_J1linearAxis[offset + axis] = row.m_linearA[axis];
            info->m_J1angularAxis[offset + axis] = row.m_angularA[axis];
            info->m_J2linearAxis[offset + axis] = row.m_linearB[axis];
            info->m_J2angularAxis[offset + axis] = row.m_angularB[axis];
        }
        info->m_constraintError[offset] = row.m_velocityTarget - info->erp * row.m_geometricError * info->fps;
        info->m_lowerLimit[offset] = row.m_minImpulse;
        info->m_upperLimit[offset] = row.m_maxImpulse;
    }
}

void btPhysXOrdinaryRigidJoint::onPhysXTgsFeedback(const btPhysXTgsFeedback& value)
{
    btTypedConstraint::onPhysXTgsFeedback(value);
    if (m_common.m_outputForce)
    {
        m_feedback.m_appliedForceBodyA = value.m_forceA;
        m_feedback.m_appliedForceBodyB = value.m_forceB;
        m_feedback.m_appliedTorqueBodyA = value.m_torqueA;
        m_feedback.m_appliedTorqueBodyB = value.m_torqueB;
    }
    if (value.m_broken) m_broken = true;
}

bool btPhysXOrdinaryRigidJoint::finalizeExtensionRow(btSolverConstraint& row, int index,
    const btContactSolverInfo& info, const btSolverBody& solverA, const btSolverBody& solverB)
{
    if (index < 0 || index >= m_prepared.m_rows.size()) return false;
    const btScalar massScaleA = m_prepared.m_linearMassScaleA;
    const btScalar massScaleB = m_prepared.m_linearMassScaleB;
    row.m_linearResponseOffsetA = massScaleA - 1;
    row.m_linearResponseOffsetB = massScaleB - 1;
    row.m_angularComponentA = getRigidBodyA().getInvInertiaTensorWorld() * row.m_relpos1CrossNormal *
        getRigidBodyA().getAngularFactor() * m_prepared.m_angularMassScaleA;
    row.m_angularComponentB = getRigidBodyB().getInvInertiaTensorWorld() * row.m_relpos2CrossNormal *
        getRigidBodyB().getAngularFactor() * m_prepared.m_angularMassScaleB;
    const btScalar response =
        row.m_contactNormal1.dot(row.m_contactNormal1 * solverA.internalGetInvMass() * massScaleA * getRigidBodyA().getLinearFactor()) +
        row.m_contactNormal2.dot(row.m_contactNormal2 * solverB.internalGetInvMass() * massScaleB * getRigidBodyB().getLinearFactor()) +
        row.m_relpos1CrossNormal.dot(row.m_angularComponentA * getRigidBodyA().getAngularFactor()) +
        row.m_relpos2CrossNormal.dot(row.m_angularComponentB * getRigidBodyB().getAngularFactor());
    const btScalar velocity =
        row.m_contactNormal1.dot(getRigidBodyA().getLinearVelocity() + solverA.m_externalForceImpulse) +
        row.m_contactNormal2.dot(getRigidBodyB().getLinearVelocity() + solverB.m_externalForceImpulse) +
        row.m_relpos1CrossNormal.dot(getRigidBodyA().getAngularVelocity() + solverA.m_externalTorqueImpulse) +
        row.m_relpos2CrossNormal.dot(getRigidBodyB().getAngularVelocity() + solverB.m_externalTorqueImpulse);
    row.m_frictionIndex = index;
    row.m_cfm = 0;
    if (!btConstraintScalarFinite(response) || !btConstraintScalarFinite(velocity) || response <= btMax(SIMD_EPSILON,getPhysXTgsSettings().m_minResponseThreshold))
    {
        row.m_lowerLimit = row.m_upperLimit = row.m_rhs = row.m_jacDiagABInv = 0;
        return true;
    }

    const btPhysXTgs1DRow& source = m_prepared.m_rows[index];
    const btScalar dt = info.m_timeStep;
    if (source.m_driveLimitIsForce)
    {
        row.m_lowerLimit = btMax(source.m_minImpulse * dt, -getBreakingImpulseThreshold());
        row.m_upperLimit = btMin(source.m_maxImpulse * dt, getBreakingImpulseThreshold());
    }
    if (source.m_spring)
    {
        const btScalar compliance = dt * (dt * source.m_stiffness + source.m_damping);
        const btScalar scale = source.m_accelerationSpring ? btScalar(1) / response : btScalar(1);
        const btScalar denominator = 1 + compliance * response * scale;
        const btScalar target = dt * source.m_damping * source.m_velocityTarget;
        row.m_jacDiagABInv = compliance * scale / denominator;
        row.m_rhs = (target - dt * source.m_stiffness * source.m_geometricError - compliance * velocity) * scale / denominator;
        row.m_cfm = 1 / denominator;
    }
    else
    {
        btScalar target = source.m_velocityTarget - info.m_erp * source.m_geometricError / dt;
        if (source.m_restitutionEnabled && source.m_geometricError < 0 &&
            velocity < -source.m_bounceThreshold)
            target = btMax(target, -source.m_restitution * velocity);
        row.m_jacDiagABInv = 1 / response;
        row.m_rhs = (target - info.m_damping * velocity) / response;
    }
    return true;
}

void btPhysXOrdinaryRigidJoint::onExtensionRowSolved(int index, btScalar impulse, btScalar dt)
{
    if (index < 0 || index >= m_prepared.m_rows.size() || dt <= 0) return;
    const btPhysXTgs1DRow& row = m_prepared.m_rows[index];
    if (row.m_outputForce)
    {
        m_linearImpulse += row.m_linearA * impulse;
        m_angularImpulse += row.m_angularA * impulse;
        if (m_common.m_outputForce)
        {
            const btScalar force = impulse / dt;
            m_feedback.m_appliedForceBodyA += row.m_linearA * force;
            m_feedback.m_appliedForceBodyB += row.m_linearB * force;
            m_feedback.m_appliedTorqueBodyA += row.m_angularA * force;
            m_feedback.m_appliedTorqueBodyB += row.m_angularB * force;
        }
    }
    if (index == m_prepared.m_rows.size() - 1)
    {
        const btVector3 torqueAtJoint = m_angularImpulse -
            m_prepared.m_body0WorldOffset.cross(m_linearImpulse);
        if (m_linearImpulse.length() / dt > m_common.m_breakForce ||
            torqueAtJoint.length() / dt > m_common.m_breakTorque)
            m_broken = true;
        publishPhysXRowFeedback(m_feedback,m_linearImpulse,torqueAtJoint,m_broken);
    }
}

void btPhysXOrdinaryRigidJoint::setParam(int, btScalar, int)
{
    m_status = btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "use the ordinary joint parameters");
}

btScalar btPhysXOrdinaryRigidJoint::getParam(int, int) const
{
    return std::numeric_limits<btScalar>::quiet_NaN();
}

void btPhysXOrdinaryRigidJoint::onPhysXActorsChanged(btRigidBody* a, btRigidBody* b, const btTransform* frames)
{
    (void)a;
    (void)b;
    m_actorToCom[0] = frames[0];
    m_actorToCom[1] = frames[1];
    m_prepared.m_rows.clear();
    for (int i = 0; i < 2; ++i)
        if ((i ? b : a) && m_frames[i].m_space == BT_CONSTRAINT_WORLD_FRAME)
            m_frames[i].m_space = BT_CONSTRAINT_ACTOR_FRAME;
    m_status = btConstraintStatus();
}

void btPhysXOrdinaryRigidJoint::onPhysXOriginShift(const btVector3& shift)
{
    for (int i = 0; i < 2; ++i)
        if (m_frames[i].m_space == BT_CONSTRAINT_WORLD_FRAME ||
            &(i ? getRigidBodyB() : getRigidBodyA()) == &getFixedBody())
            m_frames[i].m_transform.getOrigin() -= shift;
}

// PxJoint queries use the first joint frame, including the velocity of
// each anchor about its own COM. The stored frame can also be COM-relative.
namespace
{
btTransform actorWorld(const btRigidBody& body, const btTransform& actorToCom)
{
    return &body == &btTypedConstraint::getFixedBody() ? btTransform::getIdentity()
        : body.getCenterOfMassTransform() * actorToCom;
}

btConstraintLocalFrame actorLocal(const btRigidBody& body, const btTransform& pose)
{
    btConstraintLocalFrame frame;
    frame.m_space = &body == &btTypedConstraint::getFixedBody() ?
        BT_CONSTRAINT_WORLD_FRAME : BT_CONSTRAINT_ACTOR_FRAME;
    frame.m_transform = pose;
    return frame;
}
}

bool btPhysXJointKinematics::read(const btTypedConstraint& joint)
{
    const btConstraintLocalFrame* frames = joint.physXLocalFrames();
    if (!frames || joint.getConstraintType() == PHYSX_CUSTOM_CONSTRAINT_TYPE) return false;
    btPhysXJointKinematics next;
    btVector3 linear(0,0,0), angular(0,0,0);
    for (int i = 0; i != 2; ++i)
    {
        const btRigidBody& body = i ? joint.getRigidBodyB() : joint.getRigidBodyA();
        btConstraintCoordinateState state;
        state.m_comWorld = body.getCenterOfMassTransform();
        state.m_actorWorld = actorWorld(body, joint.physXActorFrame(i));
        next.m_world[i] = btConstraintFrameToWorld(frames[i], state);
        next.m_localPose[i] = frames[i].m_space == BT_CONSTRAINT_ACTOR_FRAME ?
            frames[i].m_transform : state.m_actorWorld.inverseTimes(next.m_world[i]);
        if (body.isStaticObject() && !body.isKinematicObject()) continue;
        const btScalar sign = i ? 1 : -1;
        const btVector3 r = next.m_world[i].getOrigin() - state.m_comWorld.getOrigin();
        linear += body.getVelocityInLocalPoint(r) * sign;
        angular += body.getAngularVelocity() * sign;
    }
    next.m_relativeTransform = next.m_world[0].inverseTimes(next.m_world[1]);
    next.m_relativeLinearVelocity = next.m_world[0].getBasis().transpose() * linear;
    next.m_relativeAngularVelocity = next.m_world[0].getBasis().transpose() * angular;
    if (!finite(next.m_relativeLinearVelocity) || !finite(next.m_relativeAngularVelocity) ||
        !finite(next.m_relativeTransform.getOrigin())) return false;
    *this = next;
    return true;
}

bool btPhysXJointKinematics::setLocalPose(btTypedConstraint& joint, int slot, const btTransform& pose)
{
    const btConstraintLocalFrame* frames = joint.physXLocalFrames();
    if (!frames || slot < 0 || slot > 1 || joint.getConstraintType() == PHYSX_CUSTOM_CONSTRAINT_TYPE)
        return false;
    btConstraintLocalFrame next[2] = {frames[0], frames[1]};
    next[slot] = actorLocal(slot ? joint.getRigidBodyB() : joint.getRigidBodyA(), pose);
    return joint.replacePhysXLocalFrames(next[0], next[1]);
}

bool btPhysXJointKinematics::setGlobalFrame(btTypedConstraint& joint, const btVector3* anchor, const btVector3* axis)
{
    if (!joint.physXLocalFrames() || joint.getConstraintType() == PHYSX_CUSTOM_CONSTRAINT_TYPE ||
        (anchor && !finite(*anchor))) return false;
    btMatrix3x3 basis = btMatrix3x3::getIdentity();
    if (axis)
    {
        const btScalar length = axis->length();
        if (!btConstraintScalarFinite(length) || length <= 0) return false;
        const btVector3 x = *axis / length;
        // Same tangent selection as PxSetJointGlobalFrame. Project the
        // selected pole into the plane orthogonal to the normalized X axis.
        const btVector3 pole = btFabs(x.z()) > btSqrt(btScalar(.5)) ?
            btVector3(1,0,0) : btVector3(0,0,1);
        const btVector3 y = (pole - x * x.dot(pole)).normalized();
        const btVector3 z = x.cross(y);
        basis = btMatrix3x3(x.x(),x.y(),x.z(), y.x(),y.y(),y.z(),
            z.x(),z.y(),z.z()).transpose();
    }
    btConstraintLocalFrame frames[2];
    for (int i = 0; i != 2; ++i)
    {
        const btRigidBody& body = i ? joint.getRigidBodyB() : joint.getRigidBodyA();
        const btTransform actor = actorWorld(body, joint.physXActorFrame(i));
        btTransform local = btTransform::getIdentity();
        if (anchor) local.setOrigin(actor.invXform(*anchor));
        if (axis) local.setBasis(actor.getBasis().transpose() * basis);
        frames[i] = actorLocal(body, local);
    }
    return joint.replacePhysXLocalFrames(frames[0], frames[1]);
}
