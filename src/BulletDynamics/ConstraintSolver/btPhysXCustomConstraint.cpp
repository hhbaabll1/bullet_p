/* CPU constraint connector adapter. Bullet zlib license. */
#include "btPhysXCustomConstraint.h"
#include "btPhysXJointTgsCommon.h"
#include "BulletDynamics/Dynamics/btPhysXConstraintLifecycle.h"
#include <cstring>

namespace
{
btConstraintStatus invalid(const char* text)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, text);
}

bool translate(const btPhysX1DConstraint& src, unsigned flags, btPhysXTgs1DRow& row)
{
	if (src.flags & ~127u) return false;
	row.m_linearA = src.linear0;
	row.m_angularA = src.angular0;
	row.m_linearB = -src.linear1;
	row.m_angularB = -src.angular1;
	row.m_geometricError = src.geometricError;
	row.m_velocityTarget = src.velocityTarget;
	row.m_minImpulse = src.minImpulse;
	row.m_maxImpulse = src.maxImpulse;
	row.m_solveHint = src.solveHint;
	row.m_equality = src.solveHint == BT_TGS_HINT_EQUALITY;
	row.m_angular = (src.flags & BT_PX_1D_ANGULAR) != 0;
	row.m_drive = (src.flags & BT_PX_1D_HAS_DRIVE_LIMIT) != 0;
	row.m_driveLimitIsForce = row.m_drive && (flags & BT_PX_DRIVE_LIMITS_ARE_FORCES);
	row.m_improvedSlerp = (flags & BT_PX_IMPROVED_SLERP) != 0;
	row.m_spring = (src.flags & BT_PX_1D_SPRING) != 0;
	row.m_accelerationSpring = (src.flags & BT_PX_1D_ACCELERATION_SPRING) != 0;
	row.m_keepBias = !row.m_spring && (src.flags & BT_PX_1D_KEEP_BIAS) != 0;
	row.m_outputForce = (src.flags & BT_PX_1D_OUTPUT_FORCE) != 0;
	row.m_restitutionEnabled = (src.flags & BT_PX_1D_RESTITUTION) != 0;
	if (row.m_spring)
	{
		row.m_stiffness = src.stiffness;
		row.m_damping = src.damping;
	}
	if (row.m_restitutionEnabled)
	{
		row.m_restitution = src.restitution;
		row.m_bounceThreshold = src.velocityThreshold;
		if (row.m_restitution < 0 || row.m_restitution > 1 || row.m_bounceThreshold < 0) return false;
	}
	return btPhysXTgsValidJointRow(row);
}
}

bool btPhysXCustomConstraint::validFlags(unsigned flags)
{
	return !(flags & ~(BT_PX_COLLISION_ENABLED | BT_PX_VISUALIZATION | BT_PX_DRIVE_LIMITS_ARE_FORCES |
		BT_PX_IMPROVED_SLERP | BT_PX_DISABLE_PREPROCESSING | BT_PX_ENABLE_EXTENDED_LIMITS |
		BT_PX_ALWAYS_UPDATE | BT_PX_DISABLE_CONSTRAINT));
}

btPhysXCustomConstraint::btPhysXCustomConstraint(btPhysXConstraintLifecycle& scene, uint64_t id,
	btRigidBody& a, btRigidBody& b, btPhysXConstraintConnector& connector,
	const btPhysXConstraintShaderTable& shaders, unsigned size)
	: btPhysXOrdinaryRigidJoint(PHYSX_CUSTOM_CONSTRAINT_TYPE, a, b, btTransform::getIdentity(), btTransform::getIdentity()),
	  m_scene(scene), m_connector(&connector), m_shaders(shaders), m_id(id), m_size(size),
	  m_flags(shaders.flags), m_lastDt(0), m_dirty(true), m_preparedForStep(false), m_inCallback(false)
{
	m_ignored[0] = m_ignored[1] = 0;
	btPhysXTgsSettings settings;
	settings.m_disablePreprocessing = (m_flags & BT_PX_DISABLE_PREPROCESSING) != 0;
	setPhysXTgsSettings(settings);
}

btConstraintStatus btPhysXCustomConstraint::setConstraintFunctions(btPhysXConstraintConnector& connector,
	const btPhysXConstraintShaderTable& shaders)
{
	if (m_scene.busy() || m_inCallback || !shaders.solverPrep) return invalid("missing prep callback or busy scene");
	m_scene.forgetting(this);
	m_shaders.solverPrep = shaders.solverPrep;
	m_shaders.visualize = shaders.visualize;
	m_connector = &connector;
	m_block.clear();
	m_scene.m_changing = true;
	connector.connectToConstraint(*this);
	m_scene.m_changing = false;
	return markDirty();
}

void btPhysXCustomConstraint::onExtensionRowResidual(int iteration, btScalar residual)
{
	if (!m_scene.isSolverResidualReportingEnabled()) return;
	if (iteration != m_siIteration)
	{
		m_siIteration = iteration;
		m_siResidual = btPhysXConstraintResidual();
	}
	m_siResidual.velocityIterationResidual += residual * residual;
}

btPhysXConstraintResidual btPhysXCustomConstraint::getSolverResidual() const
{
	if (!m_scene.isSolverResidualReportingEnabled()) return btPhysXConstraintResidual();
	return m_siIteration < 0 ? getPhysXTgsFeedback().m_residual : m_siResidual;
}

btConstraintStatus btPhysXCustomConstraint::release() { return m_scene.release(*this); }

void btPhysXCustomConstraint::getActors(btRigidBody*& a, btRigidBody*& b) const
{
	a = const_cast<btRigidBody*>(&getRigidBodyA());
	b = const_cast<btRigidBody*>(&getRigidBodyB());
	if (a == &getFixedBody()) a = 0;
	if (b == &getFixedBody()) b = 0;
}

bool btPhysXCustomConstraint::isValid() const
{
	btRigidBody *a, *b;
	getActors(a,b);
	btTransform frame;
	return m_scene.find(m_id) == this && a != b && (!a || m_scene.resolve(a,frame)) &&
		(!b || m_scene.resolve(b,frame)) && ((a && (!a->isStaticObject() || a->isKinematicObject())) ||
		(b && (!b->isStaticObject() || b->isKinematicObject())));
}

btConstraintStatus btPhysXCustomConstraint::setActors(btRigidBody* a, btRigidBody* b)
{
	return m_scene.setActors(*this,a,b);
}

void btPhysXCustomConstraint::onPhysXActorsChanged(btRigidBody* a, btRigidBody* b, const btTransform* frames)
{
	btPhysXOrdinaryRigidJoint::onPhysXActorsChanged(a,b,frames);
	m_dirty = true;
	m_lastDt = 0;
	m_siIteration = -1;
	updateCollision(true);
}

void btPhysXCustomConstraint::onPhysXOriginShift(const btVector3& shift)
{
	m_connector->onOriginShift(shift);
	m_dirty = true;
}

void btPhysXCustomConstraint::updateCollision(bool attached)
{
	if (m_ignored[0])
	{
		for (int i = 0; i < 2; ++i) m_ignored[i]->setIgnoreCollisionCheck(m_ignored[1-i],false);
		m_ignored[0] = m_ignored[1] = 0;
	}
	if (!attached || m_broken || (m_flags & BT_PX_COLLISION_ENABLED)) return;
	btTransform frame;
	btCollisionObject* a = m_scene.resolve(&getRigidBodyA(),frame);
	btCollisionObject* b = m_scene.resolve(&getRigidBodyB(),frame);
	if (!a || !b) return;
	m_ignored[0] = a;
	m_ignored[1] = b;
	for (int i = 0; i < 2; ++i) m_ignored[i]->setIgnoreCollisionCheck(m_ignored[1-i],true);
}

btConstraintStatus btPhysXCustomConstraint::markDirty()
{
	if (m_scene.busy() || m_inCallback) return invalid("constraint is busy");
	m_dirty = true;
	wakeEndpoints();
	return btConstraintStatus();
}

btConstraintStatus btPhysXCustomConstraint::repair()
{
	if (m_scene.busy() || m_inCallback) return invalid("constraint is busy");
	btPhysXOrdinaryRigidJoint::repair();
	m_siIteration = -1;
	onPhysXTgsFeedback(btPhysXTgsFeedback());
	updateCollision(true);
	return markDirty();
}

btConstraintStatus btPhysXCustomConstraint::setFlags(unsigned flags)
{
	if (m_scene.busy() || m_inCallback || !validFlags(flags & ~BT_PX_BROKEN) ||
		((flags & BT_PX_BROKEN) && !m_broken)) return invalid("invalid or read-only constraint flags");
	m_flags = flags & ~BT_PX_BROKEN;
	btPhysXTgsSettings settings = getPhysXTgsSettings();
	settings.m_disablePreprocessing = (flags & BT_PX_DISABLE_PREPROCESSING) != 0;
	setPhysXTgsSettings(settings);
	updateCollision(true);
	wakeEndpoints();
	return btConstraintStatus();
}

btConstraintStatus btPhysXCustomConstraint::setFlag(btPhysXConstraintFlag flag, bool enabled)
{
	const unsigned bit = flag;
	if (!validFlags(bit) || !bit || (bit & (bit-1))) return invalid("expected a writable constraint flag");
	return setFlags(enabled ? m_flags | bit : m_flags & ~bit);
}

btConstraintStatus btPhysXCustomConstraint::setBreakForce(btScalar force, btScalar torque)
{
	if (m_scene.busy() || m_inCallback) return invalid("constraint is busy");
	btConstraintCommonParameters p = m_common;
	p.m_breakForce = force;
	p.m_breakTorque = torque;
	return setCommonParameters(p);
}

void btPhysXCustomConstraint::getBreakForce(btScalar& force, btScalar& torque) const
{
	force = m_common.m_breakForce;
	torque = m_common.m_breakTorque;
}

btConstraintStatus btPhysXCustomConstraint::setMinResponseThreshold(btScalar threshold)
{
	btPhysXTgsSettings settings = getPhysXTgsSettings();
	settings.m_minResponseThreshold = threshold;
	if (m_scene.busy() || m_inCallback || !setPhysXTgsSettings(settings)) return invalid("invalid threshold or busy");
	return btConstraintStatus();
}

void btPhysXCustomConstraint::getForce(btVector3& linear, btVector3& angular) const
{
	const btScalar scale = m_lastDt > 0 ? 1 / m_lastDt : 0;
	linear = getPhysXTgsFeedback().m_linearImpulse * scale;
	angular = getPhysXTgsFeedback().m_angularImpulse * scale;
}

btTransform btPhysXCustomConstraint::bodyPose(int i) const
{
	const btRigidBody& body = i ? getRigidBodyB() : getRigidBodyA();
	return body.isStaticObject() && !body.isKinematicObject() ? btTransform::getIdentity() : body.getCenterOfMassTransform();
}

btConstraintStatus btPhysXCustomConstraint::refreshConstants()
{
	if (!m_dirty && !(m_flags & BT_PX_ALWAYS_UPDATE)) return btConstraintStatus();
	unsigned size = 0;
	const void* data = m_connector->prepareData(size);
	if (size != m_size || (size && !data)) return invalid("connector constant block size or pointer mismatch");
	if (size)
	{
		m_block.resize(int(size));
		if (data != &m_block[0]) std::memcpy(&m_block[0], data, size);
	}
	m_dirty = false;
	return btConstraintStatus();
}

void btPhysXCustomConstraint::prepareRows()
{
	if (m_preparedForStep || m_inCallback) return;
	resetPreparedRows();
	m_prepared.m_owner = this;
	m_prepared.m_breakForce = m_common.m_breakForce;
	m_prepared.m_breakTorque = m_common.m_breakTorque;
	if (m_broken || !isEnabled() || !m_common.m_enabled || (m_flags & BT_PX_DISABLE_CONSTRAINT)) return;
	const bool changing = m_scene.m_changing;
	m_scene.m_changing = m_inCallback = true;
	m_status = refreshConstants();
	if (m_status.isOk()) buildShaderRows();
	m_scene.m_changing = changing;
	m_inCallback = false;
	if (!m_status.isOk()) m_prepared.m_rows.clear();
}

void btPhysXCustomConstraint::buildShaderRows()
{
	btPhysX1DConstraint rows[MaxRows];
	btPhysXConstraintInvMassScale scales;
	m_prepared.m_body0WorldOffset.setZero();
	m_prepared.m_anchorA.setZero();
	m_prepared.m_anchorB.setZero();
	const unsigned count = m_shaders.solverPrep(rows, m_prepared.m_body0WorldOffset, MaxRows, scales,
		getConstantBlock(), bodyPose(0), bodyPose(1), (m_flags & BT_PX_ENABLE_EXTENDED_LIMITS) != 0,
		m_prepared.m_anchorA, m_prepared.m_anchorB);
	if (count > MaxRows || !btConstraintVectorFinite(m_prepared.m_anchorA) ||
		!btConstraintVectorFinite(m_prepared.m_anchorB) || !btConstraintVectorFinite(m_prepared.m_body0WorldOffset))
	{
		m_status = invalid("invalid solverPrep row count, anchors or offset");
		return;
	}
	m_prepared.m_linearMassScaleA = scales.linear0;
	m_prepared.m_linearMassScaleB = scales.linear1;
	m_prepared.m_angularMassScaleA = scales.angular0;
	m_prepared.m_angularMassScaleB = scales.angular1;
	const btScalar values[] = {scales.linear0, scales.linear1, scales.angular0, scales.angular1};
	for (int i = 0; i < 4; ++i)
		if (!btConstraintScalarFinite(values[i]) || values[i] < 0)
		{
			m_status = invalid("invalid solverPrep inverse mass scale");
			return;
		}
	for (unsigned i = 0; i < count; ++i)
	{
		btPhysXTgs1DRow row;
		if (!translate(rows[i],m_flags,row))
		{
			m_status = btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid custom 1D row",int(i));
			return;
		}
		m_prepared.m_rows.push_back(row);
	}
}

btConstraintStatus btPhysXCustomConstraint::visualize(btIDebugDraw& draw, unsigned flags)
{
	if (m_scene.busy() || m_inCallback) return invalid("constraint is busy");
	if (!m_shaders.visualize || !(m_flags & BT_PX_VISUALIZATION)) return btConstraintStatus();
	m_scene.m_changing = m_inCallback = true;
	btConstraintStatus status = refreshConstants();
	if (status.isOk()) m_shaders.visualize(draw,getConstantBlock(),bodyPose(0),bodyPose(1),flags);
	m_scene.m_changing = m_inCallback = false;
	return status;
}
