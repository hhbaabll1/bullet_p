/* Bullet reduced-coordinate articulation extension, 2026. Bullet zlib license. */
#include "btPhysXArticulation.h"
#include "BulletDynamics/ConstraintSolver/btConstraintBinary.h"

namespace
{
btConstraintStatus invalid(const char* message, int index = -1)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, message, index);
}

btTransform normalizedPose(const btTransform& pose)
{
	return btTransform(pose.getRotation().normalized(), pose.getOrigin());
}

template <typename T>
const T* at(const btAlignedObjectArray<T>& array, int index)
{
	return index >= 0 && index < array.size() ? &array[index] : 0;
}

const uint64_t kArchiveForces = UINT64_C(0x3854524158505442);  // BTPXART8
const uint64_t kArchiveLoads = UINT64_C(0x3754524158505442);  // BTPXART7
const uint64_t kArchiveRuntime = UINT64_C(0x3654524158505442);  // BTPXART6
const uint64_t kArchiveMagic = UINT64_C(0x3154524158505442);  // BTPXART1
const uint64_t kArchiveWithSphericalResidual = UINT64_C(0x3254524158505442);  // BTPXART2
const uint64_t kArchiveWithJointParameters = UINT64_C(0x3354524158505442);  // BTPXART3
const uint64_t kArchiveWithCouplings = UINT64_C(0x3454524158505442);  // BTPXART4
const uint64_t kArchiveWithNativeJointDefaults = UINT64_C(0x3554524158505442);  // BTPXART5
const int kHeaderBytes = 184;
const int kLinkBytes = 384;
const int kDofBytes = 16;
const int kJointParametersBytes = 8 * (2 + 6 * 16);
const int kMimicBytes = 8 * 8;
const int kFixedTendonBytes = 8 * 8, kTendonJointBytes = 8 * 5;
const int kSpatialTendonBytes = 8 * 5, kAttachmentBytes = 8 * 10;

uint64_t archiveSize(int links, int dofs, bool sphericalResidual, bool jointParameters = false, int parameters = 0)
{
	return kHeaderBytes + uint64_t(links) * (kLinkBytes + (sphericalResidual ? 24 : 0)) + uint64_t(dofs) * kDofBytes +
		(jointParameters ? 16 + uint64_t(parameters) * kJointParametersBytes : 0);
}

btConstraintStatus badArchive(const char* message)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_FORMAT, message);
}

bool validTendonSpring(const btPhysXArticulationTendonSpring& spring)
{
	return btConstraintScalarFinite(spring.m_stiffness) && spring.m_stiffness >= 0 &&
		btConstraintScalarFinite(spring.m_damping) && spring.m_damping >= 0 &&
		btConstraintScalarFinite(spring.m_limitStiffness) && spring.m_limitStiffness >= 0 &&
		btConstraintScalarFinite(spring.m_offset);
}

bool validTendonLength(const btPhysXArticulationTendonLength& length, btScalar limitStiffness)
{
	return btConstraintScalarFinite(length.m_restLength) && btConstraintScalarFinite(length.m_lower) &&
		btConstraintScalarFinite(length.m_upper) && (length.m_lower <= length.m_upper ||
			(limitStiffness == 0 && length.m_lower == btScalar(FLT_MAX) && length.m_upper == -btScalar(FLT_MAX)));
}

bool validTendonParent(int parent, int node)
{
	return node == 0 ? parent == -1 : (parent >= 0 && parent < node);
}

uint64_t couplingArchiveSize(const btPhysXArticulationCouplings& couplings)
{
	uint64_t size = 24 + uint64_t(couplings.m_mimicJoints.size()) * kMimicBytes;
	for (const btPhysXArticulationFixedTendon& tendon : couplings.m_fixedTendons)
		size += kFixedTendonBytes + uint64_t(tendon.m_joints.size()) * kTendonJointBytes;
	for (const btPhysXArticulationSpatialTendon& tendon : couplings.m_spatialTendons)
		size += kSpatialTendonBytes + uint64_t(tendon.m_attachments.size()) * kAttachmentBytes;
	return size;
}

void writeAxisRef(btConstraintBinary::Writer& writer, const btPhysXArticulationAxisRef& ref)
{
	writer.u64(ref.m_link);
	writer.u64(ref.m_axis);
}

btPhysXArticulationAxisRef readAxisRef(btConstraintBinary::Reader& reader, int links)
{
	const int link = reader.count(links - 1);
	const btConstraintAxis axis = btConstraintAxis(reader.enumeration(BT_CONSTRAINT_SWING2));
	return btPhysXArticulationAxisRef(link, axis);
}

void writeTendonSpring(btConstraintBinary::Writer& writer, const btPhysXArticulationTendonSpring& spring)
{
	writer.scalar(spring.m_stiffness);
	writer.scalar(spring.m_damping);
	writer.scalar(spring.m_offset);
	writer.scalar(spring.m_limitStiffness);
}

void readTendonSpring(btConstraintBinary::Reader& reader, btPhysXArticulationTendonSpring& spring)
{
	spring.m_stiffness = reader.scalar();
	spring.m_damping = reader.scalar();
	spring.m_offset = reader.scalar();
	spring.m_limitStiffness = reader.scalar();
}

void writeTendonLength(btConstraintBinary::Writer& writer, const btPhysXArticulationTendonLength& length)
{
	writer.scalar(length.m_restLength);
	writer.scalar(length.m_lower);
	writer.scalar(length.m_upper);
}

void readTendonLength(btConstraintBinary::Reader& reader, btPhysXArticulationTendonLength& length)
{
	length.m_restLength = reader.scalar();
	length.m_lower = reader.scalar();
	length.m_upper = reader.scalar();
}

void writeCouplings(btConstraintBinary::Writer& writer, const btPhysXArticulationCouplings& couplings)
{
	writer.u64(couplings.m_mimicJoints.size());
	for (int i = 0; i < couplings.m_mimicJoints.size(); ++i)
	{
		const btPhysXArticulationMimicJoint& joint = couplings.m_mimicJoints[i];
		writeAxisRef(writer, joint.m_a);
		writeAxisRef(writer, joint.m_b);
		writer.scalar(joint.m_ratio);
		writer.scalar(joint.m_offset);
		writer.scalar(joint.m_naturalFrequency);
		writer.scalar(joint.m_dampingRatio);
	}
	writer.u64(couplings.m_fixedTendons.size());
	for (const btPhysXArticulationFixedTendon& tendon : couplings.m_fixedTendons)
	{
		writeTendonSpring(writer, tendon.m_spring);
		writeTendonLength(writer, tendon.m_length);
		writer.u64(tendon.m_joints.size());
		for (int j = 0; j < tendon.m_joints.size(); ++j)
		{
			const btPhysXArticulationTendonJoint& joint = tendon.m_joints[j];
			writer.u64(joint.m_parent + 1);
			writeAxisRef(writer, joint.m_joint);
			writer.scalar(joint.m_coefficient);
			writer.scalar(joint.m_recipCoefficient);
		}
	}
	writer.u64(couplings.m_spatialTendons.size());
	for (const btPhysXArticulationSpatialTendon& tendon : couplings.m_spatialTendons)
	{
		writeTendonSpring(writer, tendon.m_spring);
		writer.u64(tendon.m_attachments.size());
		for (int j = 0; j < tendon.m_attachments.size(); ++j)
		{
			const btPhysXArticulationAttachment& point = tendon.m_attachments[j];
			writer.u64(point.m_parent + 1);
			writer.u64(point.m_link);
			writer.scalar(point.m_coefficient);
			writer.vector(point.m_offset);
			writer.u64(point.m_offsetFrame);
			writeTendonLength(writer, point.m_length);
		}
	}
}

int readRecordCount(btConstraintBinary::Reader& reader, int recordBytes)
{
	return reader.count(btMax(0, reader.m_size - reader.m_offset - 8) / recordBytes);
}

void readCouplings(btConstraintBinary::Reader& reader, int links, btPhysXArticulationCouplings& couplings)
{
	const int mimics = readRecordCount(reader, kMimicBytes);
	for (int i = 0; i < mimics && reader.m_ok; ++i)
	{
		btPhysXArticulationMimicJoint& joint = couplings.m_mimicJoints.expand();
		joint.m_a = readAxisRef(reader, links);
		joint.m_b = readAxisRef(reader, links);
		joint.m_ratio = reader.scalar();
		joint.m_offset = reader.scalar();
		joint.m_naturalFrequency = reader.scalar();
		joint.m_dampingRatio = reader.scalar();
	}
	const int fixed = readRecordCount(reader, kFixedTendonBytes + kTendonJointBytes);
	for (int i = 0; i < fixed && reader.m_ok; ++i)
	{
		couplings.m_fixedTendons.emplace_back();
		btPhysXArticulationFixedTendon& tendon = couplings.m_fixedTendons.back();
		readTendonSpring(reader, tendon.m_spring);
		readTendonLength(reader, tendon.m_length);
		const int joints = readRecordCount(reader, kTendonJointBytes);
		for (int j = 0; j < joints && reader.m_ok; ++j)
		{
			btPhysXArticulationTendonJoint& joint = tendon.m_joints.expand();
			joint.m_parent = reader.count(j) - 1;
			joint.m_joint = readAxisRef(reader, links);
			joint.m_coefficient = reader.scalar();
			joint.m_recipCoefficient = reader.scalar();
		}
	}
	const int spatial = readRecordCount(reader, kSpatialTendonBytes + kAttachmentBytes);
	for (int i = 0; i < spatial && reader.m_ok; ++i)
	{
		couplings.m_spatialTendons.emplace_back();
		btPhysXArticulationSpatialTendon& tendon = couplings.m_spatialTendons.back();
		readTendonSpring(reader, tendon.m_spring);
		const int points = readRecordCount(reader, kAttachmentBytes);
		for (int j = 0; j < points && reader.m_ok; ++j)
		{
			btPhysXArticulationAttachment& point = tendon.m_attachments.expand();
			point.m_parent = reader.count(j) - 1;
			point.m_link = reader.count(links - 1);
			point.m_coefficient = reader.scalar();
			point.m_offset = reader.vector();
			point.m_offsetFrame = btConstraintFrameSpace(reader.enumeration(BT_CONSTRAINT_ACTOR_FRAME));
			readTendonLength(reader, point.m_length);
		}
	}
}

bool validJointAxisParameters(const btPhysXArticulationJointAxisParameters& p, btScalar maxAngle)
{
	const btScalar nonnegative[] = {p.m_stiffness, p.m_damping, p.m_maxForce, p.m_maxVelocity,
		p.m_staticFrictionEffort, p.m_dynamicFrictionEffort, p.m_viscousFrictionCoefficient,
		p.m_envelope.m_maxEffort, p.m_envelope.m_maxActuatorVelocity, p.m_envelope.m_speedEffortGradient,
		p.m_envelope.m_velocityDependentResistance};
	for (unsigned i = 0; i < sizeof(nonnegative) / sizeof(nonnegative[0]); ++i)
		if (!btConstraintScalarFinite(nonnegative[i]) || nonnegative[i] < 0) return false;
	return unsigned(p.m_driveType) <= unsigned(BT_PHYSX_ART_DRIVE_ACCELERATION) &&
		p.m_staticFrictionEffort >= p.m_dynamicFrictionEffort && btConstraintScalarFinite(p.m_targetVelocity) &&
		btConstraintScalarFinite(p.m_targetPosition) && btConstraintScalarFinite(p.m_lower) && btConstraintScalarFinite(p.m_upper) &&
		p.m_lower <= p.m_upper && (maxAngle == 0 ||
			(btFabs(p.m_lower) <= maxAngle && btFabs(p.m_upper) <= maxAngle && btFabs(p.m_targetPosition) <= maxAngle));
}

void writeJointAxisParameters(btConstraintBinary::Writer& writer, const btPhysXArticulationJointAxisParameters& p)
{
	writer.u64(p.m_driveType);
	const btScalar values[] = {p.m_lower, p.m_upper, p.m_stiffness, p.m_damping, p.m_maxForce,
		p.m_targetPosition, p.m_targetVelocity, p.m_envelope.m_maxEffort, p.m_envelope.m_maxActuatorVelocity,
		p.m_envelope.m_speedEffortGradient, p.m_envelope.m_velocityDependentResistance,
		p.m_staticFrictionEffort, p.m_dynamicFrictionEffort, p.m_viscousFrictionCoefficient, p.m_maxVelocity};
	for (unsigned i = 0; i < sizeof(values) / sizeof(values[0]); ++i) writer.scalar(values[i]);
}

void readJointAxisParameters(btConstraintBinary::Reader& reader, btPhysXArticulationJointAxisParameters& p)
{
	p.m_driveType = btPhysXArticulationDriveType(reader.enumeration(BT_PHYSX_ART_DRIVE_ACCELERATION));
	btScalar* values[] = {&p.m_lower, &p.m_upper, &p.m_stiffness, &p.m_damping, &p.m_maxForce,
		&p.m_targetPosition, &p.m_targetVelocity, &p.m_envelope.m_maxEffort, &p.m_envelope.m_maxActuatorVelocity,
		&p.m_envelope.m_speedEffortGradient, &p.m_envelope.m_velocityDependentResistance,
		&p.m_staticFrictionEffort, &p.m_dynamicFrictionEffort, &p.m_viscousFrictionCoefficient, &p.m_maxVelocity};
	for (unsigned i = 0; i < sizeof(values) / sizeof(values[0]); ++i) *values[i] = reader.scalar();
}
}

btPhysXArticulationLinkDesc::btPhysXArticulationLinkDesc()
	: m_parentIndex(-1), m_jointType(BT_CONSTRAINT_ART_FIXED), m_parentPose(btTransform::getIdentity()),
	  m_childPose(btTransform::getIdentity()), m_comLocalPose(btTransform::getIdentity()), m_mass(1), m_inertia(1, 1, 1)
{
	for (int axis = 0; axis < 6; ++axis) m_motion[axis] = BT_CONSTRAINT_LOCKED;
}

btPhysXArticulation& btPhysXArticulation::operator=(const btPhysXArticulation& other)
{
	if (this == &other) return *this;
	m_id = other.m_id;
	m_fixedBase = other.m_fixedBase;
	m_runtime = other.m_runtime;
	m_hasPartialSpherical = other.m_hasPartialSpherical;
	m_useNativeJointDefaults = other.m_useNativeJointDefaults;
	m_links = other.m_links;
	m_joints = other.m_joints;
	m_dofs = other.m_dofs;
	m_jointParameters = other.m_jointParameters;
	m_couplings = other.m_couplings;
	m_state = other.m_state;
	m_linkStates = other.m_linkStates;
	m_cacheJointForces = other.m_cacheJointForces;
	m_cacheLinkForces = other.m_cacheLinkForces;
	m_linkLoads = other.m_linkLoads;
	m_lastStep = other.m_lastStep;
	++m_cacheGeneration;
	++m_stateVersion;
	++m_definitionVersion;
	return *this;
}

btConstraintStatus btPhysXArticulation::initialize(uint64_t id, bool fixedBase,
	const btAlignedObjectArray<btPhysXArticulationLinkDesc>& links, const btPhysXArticulationState* initialState)
{
	if (id == 0 || links.size() == 0) return invalid("a tree ID and a root link are required");

	btPhysXArticulation next;
	next.m_id = id;
	next.m_fixedBase = fixedBase;
	next.m_useNativeJointDefaults = m_useNativeJointDefaults;
	next.m_links.reserve(links.size());
	next.m_joints.reserve(links.size() - 1);
	for (int i = 0; i < links.size(); ++i)
	{
		btPhysXArticulationLinkDesc link = links[i];
		if (i == 0 ? link.m_parentIndex != -1 : (link.m_parentIndex < 0 || link.m_parentIndex >= i))
			return invalid("the root has no parent and each child must follow its parent", i);
		if (!btConstraintTransformValid(link.m_comLocalPose) || !btConstraintTransformValid(link.m_parentPose) ||
			!btConstraintTransformValid(link.m_childPose))
			return invalid("invalid articulation frame", i);
		if (!btConstraintScalarFinite(link.m_mass) || link.m_mass <= 0 || !btConstraintVectorFinite(link.m_inertia) ||
			link.m_inertia.x() <= 0 || link.m_inertia.y() <= 0 || link.m_inertia.z() <= 0)
			return invalid("link mass and principal moments must be finite and positive", i);
		if (unsigned(link.m_jointType) > unsigned(BT_CONSTRAINT_ART_SPHERICAL))
			return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "inbound joint type has no articulation state implementation", i);

		int activeCount = 0;
		for (int axis = 0; axis < 6; ++axis)
		{
			const btConstraintMotion motion = link.m_motion[axis];
			if (motion == BT_CONSTRAINT_LOCKED) continue;
			const bool linear = axis <= BT_CONSTRAINT_Z;
			const bool prismatic = link.m_jointType == BT_CONSTRAINT_ART_PRISMATIC;
			if ((motion != BT_CONSTRAINT_FREE && motion != BT_CONSTRAINT_LIMITED) || i == 0 ||
				link.m_jointType == BT_CONSTRAINT_ART_FIXED || linear != prismatic)
				return invalid("active axis does not match the inbound joint type", i);
			++activeCount;
		}
		if (activeCount > 1 && link.m_jointType != BT_CONSTRAINT_ART_SPHERICAL)
			return invalid("prismatic and revolute joints allow at most one active axis", i);
		if (i == 0)
		{
			if (link.m_jointType != BT_CONSTRAINT_ART_FIXED || !(link.m_parentPose == btTransform::getIdentity()) ||
				!(link.m_childPose == btTransform::getIdentity()))
				return invalid("the root has no inbound joint or joint frames", i);
		}
		else
		{
			const btPhysXArticulationLinkDesc& parent = next.m_links[link.m_parentIndex];
			btPhysXArticulationJointData joint;
			joint.m_parentComPose = normalizedPose(parent.m_comLocalPose).inverseTimes(normalizedPose(link.m_parentPose));
			joint.m_childComPose = normalizedPose(link.m_comLocalPose).inverseTimes(normalizedPose(link.m_childPose));
			if (!btConstraintTransformValid(joint.m_parentComPose) || !btConstraintTransformValid(joint.m_childComPose))
				return invalid("joint COM-space frame overflow", i);
			joint.m_dofOffset = next.m_dofs.size();
			joint.m_dofCount = activeCount;
			joint.m_parametersIndex = -1;
			for (int axis = 0; axis < 6; ++axis)
			{
				if (link.m_motion[axis] == BT_CONSTRAINT_LOCKED) continue;
				const int component = axis >= BT_CONSTRAINT_TWIST ? axis - BT_CONSTRAINT_TWIST : axis;
				const btPhysXArticulationDof dof = {i, btConstraintAxis(axis), joint.m_childComPose.getBasis().getColumn(component)};
				next.m_dofs.push_back(dof);
			}
			if (!activeCount)
				link.m_jointType = BT_CONSTRAINT_ART_FIXED;  // PhysX scene insertion canonicalizes an all-locked joint.
			else if (link.m_jointType == BT_CONSTRAINT_ART_SPHERICAL && activeCount < 3)
				next.m_hasPartialSpherical = true;
			next.m_joints.push_back(joint);
		}
		next.m_links.push_back(link);
	}

	btPhysXArticulationState zeroState;
	if (!initialState)
	{
		zeroState.m_jointPosition.resize(next.getDofCount(), btScalar(0));
		zeroState.m_jointVelocity.resize(next.getDofCount(), btScalar(0));
		initialState = &zeroState;
	}
	const btConstraintStatus status = next.setState(*initialState);
	if (status.isOk()) *this = next;
	return status;
}

btConstraintStatus btPhysXArticulation::setJointFrames(int link, const btTransform& parentPose,
	const btTransform& childPose, bool autowake)
{
	if (link <= 0 || link >= getLinkCount()) return invalid("expected an inbound joint",link);

	btPhysXArticulationLinkDesc desc = m_links[link];
	desc.m_parentPose = parentPose;
	desc.m_childPose = childPose;
	btPhysXArticulation updated;
	const auto status = prepareLinkChange(link,desc,updated);
	if (status.isOk()) commitLinkChange(link,updated,autowake);
	return status;
}

btConstraintStatus btPhysXArticulation::prepareLinkChange(int link, const btPhysXArticulationLinkDesc& desc,
	btPhysXArticulation& updated) const
{
	// Validate the whole configuration and evaluate kinematics before publishing.
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = m_links;
	links[link] = desc;
	return updated.initialize(m_id,m_fixedBase,links,&m_state);
}

void btPhysXArticulation::commitLinkChange(int link, const btPhysXArticulation& updated, bool autowake)
{
	// The topology and parameter indices stay live. A COM shift affects both
	// sides of the inbound joint and the parent frame of every direct child.
	m_links[link] = updated.m_links[link];
	for (int child = 1; child < getLinkCount(); ++child)
	{
		if (child != link && m_links[child].m_parentIndex != link) continue;
		auto& joint = m_joints[child-1];
		joint.m_parentComPose = updated.m_joints[child-1].m_parentComPose;
		joint.m_childComPose = updated.m_joints[child-1].m_childComPose;
		for (int i = joint.m_dofOffset; i < joint.m_dofOffset + joint.m_dofCount; ++i)
			m_dofs[i].m_axisInChildCom = updated.m_dofs[i].m_axisInChildCom;
	}
	m_linkStates = updated.m_linkStates;
	m_lastStep = btPhysXArticulationStepData();
	++m_stateVersion;
	++m_frameVersion;
	if (autowake) autoWake(true,true);
}

btConstraintStatus btPhysXArticulation::commitState(const btPhysXArticulationState& state, bool keepSolverFeedback)
{
	const btConstraintStatus status = evaluateState(state, m_linkStates);
	if (!status.isOk()) return status;
	if (&state != &m_state) m_state = state;
	if (!keepSolverFeedback) m_lastStep = btPhysXArticulationStepData();
	++m_stateVersion;
	return btConstraintStatus();
}

void btPhysXArticulation::setUseNativeJointDefaults(bool enabled)
{
	if (m_useNativeJointDefaults == enabled) return;
	m_useNativeJointDefaults = enabled;
	++m_stateVersion;
}

btConstraintStatus btPhysXArticulation::setJointParameters(int linkIndex, const btPhysXArticulationJointParameters& parameters, bool autowake)
{
	const btPhysXArticulationJointData* joint = getInboundJoint(linkIndex);
	if (!joint || !joint->m_dofCount) return invalid("internal parameters require an active inbound joint", linkIndex);
	if (!btConstraintScalarFinite(parameters.m_frictionCoefficient) || parameters.m_frictionCoefficient < 0)
		return invalid("invalid legacy joint friction coefficient", linkIndex);
	const btConstraintArticulationJointType type = m_links[linkIndex].m_jointType;
	const btScalar maxAngle = type == BT_CONSTRAINT_ART_REVOLUTE ? SIMD_2_PI :
		(type == BT_CONSTRAINT_ART_SPHERICAL ? SIMD_PI : btScalar(0));
	for (int i = 0; i < 6; ++i)
		if (!validJointAxisParameters(parameters.m_axes[i], maxAngle)) return invalid("invalid internal joint axis parameters", linkIndex);
	const int index = joint->m_parametersIndex;
	if (index < 0)
	{
		const btPhysXArticulationJointParameters copy = parameters;
		m_joints[linkIndex - 1].m_parametersIndex = m_jointParameters.size();
		m_jointParameters.push_back(copy);
	}
	else m_jointParameters[index] = parameters;
	autoWake(autowake,false);
	++m_stateVersion;
	return btConstraintStatus();
}

const btPhysXArticulationJointParameters* btPhysXArticulation::getJointParameters(int linkIndex) const
{
	const btPhysXArticulationJointData* joint = getInboundJoint(linkIndex);
	if (!joint || !joint->m_dofCount) return 0;
	if (joint->m_parametersIndex >= 0) return &m_jointParameters[joint->m_parametersIndex];
	static const btPhysXArticulationJointParameters defaults;
	return m_useNativeJointDefaults ? &defaults : 0;
}

btConstraintStatus btPhysXArticulation::setCouplings(const btPhysXArticulationCouplings& couplings, bool autowake)
{
	if (!getLinkCount()) return invalid("couplings require an initialized articulation");
	for (int i = 0; i < couplings.m_mimicJoints.size(); ++i)
	{
		const btPhysXArticulationMimicJoint& joint = couplings.m_mimicJoints[i];
		const int a = getDofIndex(joint.m_a.m_link, joint.m_a.m_axis);
		const int b = getDofIndex(joint.m_b.m_link, joint.m_b.m_axis);
		if (a < 0 || b < 0 || a == b) return invalid("mimic requires two different active axes of this tree", i);
		if (!btConstraintScalarFinite(joint.m_ratio) || joint.m_ratio == 0 || !btConstraintScalarFinite(joint.m_offset) ||
			!btConstraintScalarFinite(joint.m_naturalFrequency) || !btConstraintScalarFinite(joint.m_dampingRatio))
			return invalid("invalid mimic parameters", i);
	}
	for (std::size_t i = 0; i < couplings.m_fixedTendons.size(); ++i)
	{
		const btPhysXArticulationFixedTendon& tendon = couplings.m_fixedTendons[i];
		if (!validTendonSpring(tendon.m_spring) || !validTendonLength(tendon.m_length, tendon.m_spring.m_limitStiffness) ||
			!tendon.m_joints.size())
			return invalid("invalid fixed tendon parameters or missing root", int(i));
		btAlignedObjectArray<unsigned char> usedLinks;
		usedLinks.resize(getLinkCount(), 0);
		for (int j = 0; j < tendon.m_joints.size(); ++j)
		{
			const btPhysXArticulationTendonJoint& joint = tendon.m_joints[j];
			const btPhysXArticulationLinkDesc* link = getLink(joint.m_joint.m_link);
			if (!link || !validTendonParent(joint.m_parent, j) || unsigned(joint.m_joint.m_axis) > BT_CONSTRAINT_SWING2 ||
				!btConstraintScalarFinite(joint.m_coefficient) || !btConstraintScalarFinite(joint.m_recipCoefficient))
				return invalid("invalid fixed tendon joint", int(i));
			if (usedLinks[joint.m_joint.m_link] || (j > 0 &&
				(link->m_parentIndex != tendon.m_joints[joint.m_parent].m_joint.m_link ||
					getDofIndex(joint.m_joint.m_link, joint.m_joint.m_axis) < 0)))
				return invalid("fixed tendon members must follow directly connected active joints", int(i));
			usedLinks[joint.m_joint.m_link] = 1;
		}
	}
	for (std::size_t i = 0; i < couplings.m_spatialTendons.size(); ++i)
	{
		const btPhysXArticulationSpatialTendon& tendon = couplings.m_spatialTendons[i];
		const int count = tendon.m_attachments.size();
		if (!validTendonSpring(tendon.m_spring) || !count) return invalid("invalid spatial tendon parameters or missing root", int(i));
		btAlignedObjectArray<unsigned char> hasChild;
		hasChild.resize(count, 0);
		for (int j = 0; j < count; ++j)
		{
			const btPhysXArticulationAttachment& point = tendon.m_attachments[j];
			if (!getLink(point.m_link) || !validTendonParent(point.m_parent, j) ||
				!btConstraintVectorFinite(point.m_offset) || !btConstraintScalarFinite(point.m_coefficient) ||
				(point.m_offsetFrame != BT_CONSTRAINT_ACTOR_FRAME && point.m_offsetFrame != BT_CONSTRAINT_COM_FRAME))
				return invalid("invalid spatial tendon attachment", int(i));
			if (j > 0) hasChild[point.m_parent] = 1;
		}
		for (int j = 0; j < count; ++j)
		{
			const btScalar limitStiffness = j > 0 && !hasChild[j] ? tendon.m_spring.m_limitStiffness : btScalar(0);
			if (!validTendonLength(tendon.m_attachments[j].m_length, limitStiffness))
				return invalid("invalid spatial tendon leaf length or limits", int(i));
		}
	}
	if (&couplings != &m_couplings) m_couplings = couplings;
	autoWake(autowake,false);
	++m_stateVersion;
	return btConstraintStatus();
}

btQuaternion btPhysXArticulation::getJointRotation(int linkIndex, const btPhysXArticulationState& state) const
{
	const btPhysXArticulationJointData& joint = m_joints[linkIndex - 1];
	const btConstraintArticulationJointType type = m_links[linkIndex].m_jointType;
	if (type == BT_CONSTRAINT_ART_REVOLUTE || type == BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED)
	{
		btVector3 axis(0, 0, 0);
		axis[m_dofs[joint.m_dofOffset].m_axis - BT_CONSTRAINT_TWIST] = 1;
		return btQuaternion(axis, state.m_jointPosition[joint.m_dofOffset]);
	}
	if (type == BT_CONSTRAINT_ART_SPHERICAL)
	{
		btVector3 rotation = state.m_sphericalPositionResidual.size() ? state.m_sphericalPositionResidual[linkIndex] : btVector3(0, 0, 0);
		for (int d = joint.m_dofOffset; d < joint.m_dofOffset + joint.m_dofCount; ++d)
			rotation[m_dofs[d].m_axis - BT_CONSTRAINT_TWIST] = state.m_jointPosition[d];
		const btScalar angle = rotation.length();
		if (angle > btScalar(1e-10)) return btQuaternion(rotation, angle);
	}
	return btQuaternion::getIdentity();
}

btSpatialMotionVector btPhysXArticulation::getJointMotion(int dofIndex, const btTransform& childCom) const
{
	const btPhysXArticulationDof& dof = m_dofs[dofIndex];
	const btVector3 axis = childCom.getBasis() * dof.m_axisInChildCom;
	if (dof.m_axis <= BT_CONSTRAINT_Z) return btSpatialMotionVector(btVector3(0, 0, 0), axis);
	const btVector3 pivotToCom = -(childCom.getBasis() * m_joints[dof.m_linkIndex - 1].m_childComPose.getOrigin());
	return btSpatialMotionVector(axis, axis.cross(pivotToCom));
}

btTransform btPhysXArticulation::computeLinkComPose(int linkIndex, const btTransform& parentCom,
	const btPhysXArticulationState& state) const
{
	const btPhysXArticulationJointData& joint = m_joints[linkIndex - 1];
	btTransform jointWorld = normalizedPose(parentCom * joint.m_parentComPose);
	switch (m_links[linkIndex].m_jointType)
	{
	case BT_CONSTRAINT_ART_FIXED:
		break;
	case BT_CONSTRAINT_ART_PRISMATIC:
	{
		const int d = joint.m_dofOffset;
		jointWorld.getOrigin() += jointWorld.getBasis().getColumn(m_dofs[d].m_axis) * state.m_jointPosition[d];
		break;
	}
	default:
		jointWorld.setRotation(jointWorld.getRotation() * getJointRotation(linkIndex, state));
		break;
	}
	return normalizedPose(jointWorld * joint.m_childComPose.inverse());
}

btConstraintStatus btPhysXArticulation::evaluateState(const btPhysXArticulationState& state,
	btAlignedObjectArray<btPhysXArticulationLinkState>& links) const
{
	if (getLinkCount() == 0) return invalid("articulation is not initialized");
	if (state.m_jointPosition.size() != getDofCount() || state.m_jointVelocity.size() != getDofCount())
		return invalid("state dimensions do not match the tree's active joint DOFs");
	if (state.m_sphericalPositionResidual.size() && (!m_hasPartialSpherical ||
		state.m_sphericalPositionResidual.size() != getLinkCount()))
		return invalid("spherical position residuals must follow tree link order");
	if (!btConstraintTransformValid(state.m_rootPose) || !btConstraintVectorFinite(state.m_rootLinearVelocity) ||
		!btConstraintVectorFinite(state.m_rootAngularVelocity))
		return invalid("invalid articulation root state", 0);
	for (int i = 0; i < getDofCount(); ++i)
	{
		if (!btConstraintScalarFinite(state.m_jointPosition[i]) || !btConstraintScalarFinite(state.m_jointVelocity[i]))
			return invalid("nonfinite joint state", m_dofs[i].m_linkIndex);
		if (m_links[m_dofs[i].m_linkIndex].m_jointType == BT_CONSTRAINT_ART_SPHERICAL &&
			btFabs(state.m_jointPosition[i]) > SIMD_PI + btScalar(4) * SIMD_EPSILON)
			return invalid("spherical joint position component exceeds pi", m_dofs[i].m_linkIndex);
	}
	for (int i = 0; i < state.m_sphericalPositionResidual.size(); ++i)
	{
		const btVector3& residual = state.m_sphericalPositionResidual[i];
		for (int axis = 0; axis < 3; ++axis)
		{
			const bool lockedSpherical = m_links[i].m_jointType == BT_CONSTRAINT_ART_SPHERICAL &&
				m_links[i].m_motion[axis + BT_CONSTRAINT_TWIST] == BT_CONSTRAINT_LOCKED;
			if (!btConstraintScalarFinite(residual[axis]) ||
				(lockedSpherical ? btFabs(residual[axis]) > SIMD_PI + btScalar(4) * SIMD_EPSILON : residual[axis] != 0))
				return invalid("spherical position residual must belong to a locked angular axis", i);
		}
	}

	btAlignedObjectArray<btPhysXArticulationLinkState> next;
	next.reserve(getLinkCount());
	btPhysXArticulationLinkState root;
	root.m_actorWorld = normalizedPose(state.m_rootPose);
	root.m_comWorld = root.m_actorWorld * normalizedPose(m_links[0].m_comLocalPose);
	root.m_linearVelocity = state.m_rootLinearVelocity;
	root.m_angularVelocity = state.m_rootAngularVelocity;
	if (!btConstraintTransformValid(root.m_comWorld)) return invalid("root COM pose overflow", 0);
	next.push_back(root);

	for (int i = 1; i < getLinkCount(); ++i)
	{
		const btPhysXArticulationLinkDesc& link = m_links[i];
		const btPhysXArticulationJointData& joint = m_joints[i - 1];
		const btPhysXArticulationLinkState& parent = next[link.m_parentIndex];
		btPhysXArticulationLinkState child;
		child.m_comWorld = computeLinkComPose(i, parent.m_comWorld, state);
		child.m_actorWorld = child.m_comWorld * normalizedPose(link.m_comLocalPose).inverse();
		child.m_angularVelocity = parent.m_angularVelocity;
		const btVector3 offset = child.m_comWorld.getOrigin() - parent.m_comWorld.getOrigin();
		child.m_linearVelocity = parent.m_linearVelocity + parent.m_angularVelocity.cross(offset);
		for (int d = joint.m_dofOffset; d < joint.m_dofOffset + joint.m_dofCount; ++d)
		{
			const btSpatialMotionVector motion = getJointMotion(d, child.m_comWorld) * state.m_jointVelocity[d];
			child.m_angularVelocity += motion.getAngular();
			child.m_linearVelocity += motion.getLinear();
		}
		if (!btConstraintTransformValid(child.m_comWorld) || !btConstraintTransformValid(child.m_actorWorld) ||
			!btConstraintVectorFinite(child.m_linearVelocity) || !btConstraintVectorFinite(child.m_angularVelocity))
			return invalid("derived link state overflow", i);
		next.push_back(child);
	}
	links = next;
	return btConstraintStatus();
}

const btPhysXArticulationLinkDesc* btPhysXArticulation::getLink(int linkIndex) const { return at(m_links, linkIndex); }
const btPhysXArticulationLinkState* btPhysXArticulation::getLinkState(int linkIndex) const { return at(m_linkStates, linkIndex); }
const btPhysXArticulationDof* btPhysXArticulation::getDof(int dofIndex) const { return at(m_dofs, dofIndex); }

const btPhysXArticulationJointData* btPhysXArticulation::getInboundJoint(int linkIndex) const
{
	return linkIndex > 0 ? at(m_joints, linkIndex - 1) : 0;
}

int btPhysXArticulation::getDofIndex(int linkIndex, btConstraintAxis axis) const
{
	const btPhysXArticulationJointData* joint = getInboundJoint(linkIndex);
	if (!joint) return -1;
	for (int i = joint->m_dofOffset; i < joint->m_dofOffset + joint->m_dofCount; ++i)
		if (m_dofs[i].m_axis == axis) return i;
	return -1;
}

btConstraintStatus btPhysXArticulation::read(const btConstraintObjectRef& object, btConstraintCoordinateState& out) const
{
	if (object.m_domain != BT_CONSTRAINT_MULTIBODY_LINK || object.m_id != m_id ||
		object.m_link < -1 || object.m_link >= getLinkCount() - 1)
		return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE, "reference does not name a link in this tree");
	const int linkIndex = object.m_link + 1;
	const btPhysXArticulationLinkState& link = m_linkStates[linkIndex];
	btConstraintCoordinateState next;
	next.m_actorWorld = link.m_actorWorld;
	next.m_comWorld = link.m_comWorld;
	next.m_linearVelocity = link.m_linearVelocity;
	next.m_angularVelocity = link.m_angularVelocity;
	const btPhysXArticulationJointData* joint = getInboundJoint(linkIndex);
	if (joint)
		for (int i = joint->m_dofOffset; i < joint->m_dofOffset + joint->m_dofCount; ++i)
		{
			next.m_position.push_back(m_state.m_jointPosition[i]);
			next.m_velocity.push_back(m_state.m_jointVelocity[i]);
		}
	out = next;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulation::writeBinary(btAlignedObjectArray<unsigned char>& bytes) const
{
	if (getLinkCount() == 0) return invalid("articulation is not initialized");
	const bool sphericalResidual = m_state.m_sphericalPositionResidual.size() != 0;
	const bool runtime = m_runtime.enabled();
	if (runtime && !m_runtime.valid(getLinkCount())) return badArchive("invalid runtime state");
	const bool couplings = runtime || m_useNativeJointDefaults || !m_couplings.empty();
	const bool jointParameters = m_jointParameters.size() != 0 || couplings;
	const bool jointsLoaded = m_cacheJointForces.size() != 0;
	const bool linksLoaded = m_cacheLinkForces.size() != 0;
	const bool direct = m_linkLoads.size()!=0;
	const uint64_t extra = (jointsLoaded || linksLoaded || direct) ? 24 + 8*uint64_t(m_cacheJointForces.size()) +
		48*uint64_t(m_cacheLinkForces.size()) + 64*uint64_t(m_linkLoads.size()) : 0;
	const uint64_t size = extra + archiveSize(getLinkCount(), getDofCount(), sphericalResidual, jointParameters, m_jointParameters.size()) +
		(couplings ? couplingArchiveSize(m_couplings) : 0) +
		(runtime ? 88 + uint64_t(getLinkCount()) * 96 : 0);
	if (size > uint64_t(std::numeric_limits<int>::max())) return badArchive("articulation archive exceeds the byte array capacity");
	btAlignedObjectArray<unsigned char> next;
	next.reserve(int(size));
	btConstraintBinary::Writer writer(next);
	if (extra)
	{
		writer.u64(direct ? kArchiveForces : kArchiveLoads);
		writer.flag(jointsLoaded);
		writer.flag(linksLoaded);
	}
	writer.u64(runtime ? kArchiveRuntime : m_useNativeJointDefaults ? kArchiveWithNativeJointDefaults :
		(couplings ? kArchiveWithCouplings : (jointParameters ? kArchiveWithJointParameters :
			(sphericalResidual ? kArchiveWithSphericalResidual : kArchiveMagic))));
	writer.u64(m_id);
	writer.flag(m_fixedBase);
	writer.u64(getLinkCount());
	writer.u64(getDofCount());
	for (int i = 0; i < m_cacheJointForces.size(); ++i) writer.scalar(m_cacheJointForces[i]);
	for (int i = 0; i < m_cacheLinkForces.size(); ++i)
	{
		writer.vector(m_cacheLinkForces[i].getLinear());
		writer.vector(m_cacheLinkForces[i].getAngular());
	}
	for (int i=0; i<m_linkLoads.size(); ++i)
	{
		const auto& load=m_linkLoads[i];
		writer.vector(load.m_linear);
		writer.vector(load.m_angular);
		writer.flag(load.m_retain);
		writer.flag(load.m_accelerationDirty);
	}
	writer.transform(m_state.m_rootPose);
	writer.vector(m_state.m_rootLinearVelocity);
	writer.vector(m_state.m_rootAngularVelocity);
	for (int i = 0; i < getLinkCount(); ++i)
	{
		const btPhysXArticulationLinkDesc& link = m_links[i];
		writer.u64(uint64_t(link.m_parentIndex + 1));
		writer.u64(link.m_jointType);
		for (int axis = 0; axis < 6; ++axis) writer.u64(link.m_motion[axis]);
		writer.transform(link.m_parentPose);
		writer.transform(link.m_childPose);
		writer.transform(link.m_comLocalPose);
		writer.scalar(link.m_mass);
		writer.vector(link.m_inertia);
	}
	for (int i = 0; i < getDofCount(); ++i)
	{
		writer.scalar(m_state.m_jointPosition[i]);
		writer.scalar(m_state.m_jointVelocity[i]);
	}
	if (jointParameters) writer.flag(sphericalResidual);
	for (int i = 0; i < m_state.m_sphericalPositionResidual.size(); ++i)
		writer.vector(m_state.m_sphericalPositionResidual[i]);
	if (jointParameters)
	{
		writer.u64(m_jointParameters.size());
		for (int i = 1; i < getLinkCount(); ++i)
			if (const btPhysXArticulationJointParameters* p = at(m_jointParameters, m_joints[i - 1].m_parametersIndex))
			{
				writer.u64(i);
				writer.scalar(p->m_frictionCoefficient);
				for (int axis = 0; axis < 6; ++axis) writeJointAxisParameters(writer, p->m_axes[axis]);
			}
	}
	if (couplings) writeCouplings(writer, m_couplings);
	if (runtime)
	{
		writer.flag(m_useNativeJointDefaults);
		writer.scalar(m_runtime.m_settings.m_sleepThreshold);
		writer.scalar(m_runtime.m_settings.m_stabilizationThreshold);
		writer.scalar(m_runtime.m_settings.m_wakeCounterReset);
		writer.flag(m_runtime.m_settings.m_enableStabilization);
		writer.scalar(m_runtime.m_wakeCounter);
		writer.scalar(m_runtime.m_freezeTime);
		writer.scalar(m_runtime.m_accelerationScale);
		writer.flag(m_runtime.m_sleeping);
		writer.flag(m_runtime.m_frozen);
		writer.flag(m_runtime.m_readyForSleep);
		for (int i = 0; i < getLinkCount(); ++i)
		{
			const btPhysXMotionSettings& m = m_runtime.m_motion[i];
			writer.scalar(m.m_linearDamping);
			writer.scalar(m.m_angularDamping);
			writer.scalar(m.m_maxLinearVelocity);
			writer.scalar(m.m_maxAngularVelocity);
			writer.flag(m.m_disableGravity);
			const btPhysXSleepFilter& filter = m_runtime.m_filters[i];
			writer.scalar(filter.m_wakeCounter);
			writer.vector(filter.m_linear);
			writer.vector(filter.m_angular);
		}
	}
	bytes = next;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulation::readBinary(const unsigned char* bytes, int size)
{
	if (!bytes || size < kHeaderBytes) return badArchive("truncated articulation archive header");
	btConstraintBinary::Reader reader(bytes, size);
	uint64_t magic = reader.u64();
	const bool direct = magic == kArchiveForces;
	const bool loads = direct || magic == kArchiveLoads;
	const bool jointsLoaded = loads && reader.flag();
	const bool linksLoaded = loads && reader.flag();
	if (loads)
	{
		if (!jointsLoaded && !linksLoaded && !direct) return badArchive("missing articulation loads");
		magic = reader.u64();
	}
	const bool runtime = magic == kArchiveRuntime;
	const bool nativeJointDefaults = runtime || magic == kArchiveWithNativeJointDefaults;
	const bool couplings = magic == kArchiveWithCouplings || nativeJointDefaults;
	const bool jointParameters = magic == kArchiveWithJointParameters || couplings;
	bool sphericalResidual = magic == kArchiveWithSphericalResidual;
	if (magic != kArchiveMagic && !sphericalResidual && !jointParameters) return badArchive("invalid articulation archive version or magic");
	const uint64_t id = reader.u64();
	const bool fixedBase = reader.flag();
	const int links = reader.count((size - kHeaderBytes) / kLinkBytes);
	const int dofs = reader.count((size - kHeaderBytes) / kDofBytes);
	if (loads)
	{
		const uint64_t extra = 24 + (jointsLoaded ? 8*uint64_t(dofs) : 0) + (linksLoaded ? 48*uint64_t(links) : 0) +
			(direct ? 64*uint64_t(links) : 0);
		if (extra > uint64_t(size) || (jointsLoaded && !dofs)) return badArchive("invalid articulation load counts");
		size -= int(extra);
	}
	const uint64_t minimumSize = archiveSize(links, dofs, sphericalResidual, jointParameters);
	if (!reader.m_ok || !links || (jointParameters ? uint64_t(size) < minimumSize : uint64_t(size) != minimumSize))
		return badArchive("invalid articulation archive counts or size");

	btAlignedObjectArray<btScalar> jointForces;
	btAlignedObjectArray<btSpatialForceVector> linkForces;
	if (jointsLoaded)
		for (int i = 0; i < dofs; ++i)
		{
			const btScalar value = reader.scalar();
			if (!btConstraintScalarFinite(value)) return badArchive("invalid joint force");
			jointForces.push_back(value);
		}
	if (linksLoaded)
	{
		linkForces.resize(links);
		for (int i = 0; i < links; ++i)
		{
			const btVector3 force = reader.vector(), torque = reader.vector();
			if (!btConstraintVectorFinite(force) || !btConstraintVectorFinite(torque))
				return badArchive("invalid link force");
			linkForces[i].setLinear(force);
			linkForces[i].setAngular(torque);
		}
	}
	btPhysXArticulationState state;
	btAlignedObjectArray<btPhysXForceState> directLoads;
	if (direct)
	{
		directLoads.resize(links);
		for (int i=0; i<links; ++i)
		{
			auto& load=directLoads[i];
			load.m_linear=reader.vector();
			load.m_angular=reader.vector();
			load.m_retain=reader.flag();
			load.m_accelerationDirty=reader.flag();
			if (!reader.m_ok || !load.valid()) return badArchive("invalid link acceleration");
		}
	}
	state.m_rootPose = reader.transform();
	state.m_rootLinearVelocity = reader.vector();
	state.m_rootAngularVelocity = reader.vector();
	btAlignedObjectArray<btPhysXArticulationLinkDesc> definitions;
	definitions.reserve(links);
	for (int i = 0; i < links && reader.m_ok; ++i)
	{
		btPhysXArticulationLinkDesc link;
		link.m_parentIndex = reader.count(i) - 1;
		link.m_jointType = btConstraintArticulationJointType(reader.enumeration(BT_CONSTRAINT_ART_SPHERICAL));
		for (int axis = 0; axis < 6; ++axis)
			link.m_motion[axis] = btConstraintMotion(reader.enumeration(BT_CONSTRAINT_FREE));
		link.m_parentPose = reader.transform();
		link.m_childPose = reader.transform();
		link.m_comLocalPose = reader.transform();
		link.m_mass = reader.scalar();
		link.m_inertia = reader.vector();
		definitions.push_back(link);
	}
	state.m_jointPosition.reserve(dofs);
	state.m_jointVelocity.reserve(dofs);
	for (int i = 0; i < dofs && reader.m_ok; ++i)
	{
		state.m_jointPosition.push_back(reader.scalar());
		state.m_jointVelocity.push_back(reader.scalar());
	}
	if (jointParameters) sphericalResidual = reader.flag();
	if (sphericalResidual)
	{
		state.m_sphericalPositionResidual.reserve(links);
		for (int i = 0; i < links && reader.m_ok; ++i)
			state.m_sphericalPositionResidual.push_back(reader.vector());
	}
	const int count = jointParameters ? reader.count(links - 1) : 0;
	const uint64_t parameterEnd = archiveSize(links, dofs, sphericalResidual, jointParameters, count);
	if (!reader.m_ok || (couplings ? uint64_t(size) < parameterEnd : (uint64_t(size) != parameterEnd || (jointParameters && !count))))
		return badArchive("invalid articulation archive parameter count or size");
	btPhysXArticulation next;
	next.m_useNativeJointDefaults = nativeJointDefaults;
	btConstraintStatus status = next.initialize(id, fixedBase, definitions, &state);
	int previousLink = 0;
	for (int i = 0; i < count && status.isOk(); ++i)
	{
		const int link = reader.count(links - 1);
		if (!reader.m_ok || link <= previousLink) return badArchive("invalid articulation archive parameter link index");
		btPhysXArticulationJointParameters p;
		p.m_frictionCoefficient = reader.scalar();
		for (int axis = 0; axis < 6; ++axis) readJointAxisParameters(reader, p.m_axes[axis]);
		status = next.setJointParameters(link, p);
		previousLink = link;
	}
	if (couplings && status.isOk())
	{
		btPhysXArticulationCouplings definition;
		readCouplings(reader, links, definition);
		if (!reader.m_ok || (!runtime && !reader.finished()) || (!nativeJointDefaults && definition.empty()))
			return badArchive("invalid articulation coupling records");
		status = next.setCouplings(definition);
	}
	if (runtime && status.isOk())
	{
		next.m_useNativeJointDefaults = reader.flag();
		btPhysXRuntimeState& rt = next.m_runtime;
		rt.m_settings.m_sleepThreshold = reader.scalar();
		rt.m_settings.m_stabilizationThreshold = reader.scalar();
		rt.m_settings.m_wakeCounterReset = reader.scalar();
		rt.m_settings.m_enableStabilization = reader.flag();
		rt.m_wakeCounter = reader.scalar();
		rt.m_freezeTime = reader.scalar();
		rt.m_accelerationScale = reader.scalar();
		rt.m_sleeping = reader.flag();
		rt.m_frozen = reader.flag();
		rt.m_readyForSleep = reader.flag();
		rt.m_motion.resize(links);
		rt.m_filters.resize(links);
		for (int i = 0; i < links && reader.m_ok; ++i)
		{
			btPhysXMotionSettings& m = rt.m_motion[i];
			m.m_linearDamping = reader.scalar();
			m.m_angularDamping = reader.scalar();
			m.m_maxLinearVelocity = reader.scalar();
			m.m_maxAngularVelocity = reader.scalar();
			m.m_disableGravity = reader.flag();
			btPhysXSleepFilter& filter = rt.m_filters[i];
			filter.m_wakeCounter = reader.scalar();
			filter.m_linear = reader.vector();
			filter.m_angular = reader.vector();
		}
		if (!reader.finished() || !rt.valid(links)) return badArchive("invalid articulation runtime state");
		if (rt.m_sleeping)
		{
			if (!state.m_rootLinearVelocity.isZero() || !state.m_rootAngularVelocity.isZero())
				return badArchive("sleeping root has nonzero velocity");
			for (int i = 0; i < dofs; ++i)
				if (state.m_jointVelocity[i] != 0) return badArchive("sleeping joint has nonzero velocity");
		}
	}
	if (status.m_code == BT_CONSTRAINT_INVALID_PARAMETER)
		return btConstraintStatus(BT_CONSTRAINT_INVALID_FORMAT, status.m_message, status.m_index);
	if (!status.isOk()) return status;
	if (!reader.finished()) return badArchive("invalid articulation archive fields");
	next.m_cacheJointForces = jointForces;
	next.m_cacheLinkForces = linkForces;
	next.m_linkLoads = directLoads;
	*this = next;
	return status;
}
