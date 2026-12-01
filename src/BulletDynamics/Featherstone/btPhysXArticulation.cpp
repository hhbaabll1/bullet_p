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

const uint64_t kArchiveMagic = UINT64_C(0x3154524158505442);  // BTPXART1
const uint64_t kArchiveWithSphericalResidual = UINT64_C(0x3254524158505442);  // BTPXART2
const int kHeaderBytes = 184;
const int kLinkBytes = 384;
const int kDofBytes = 16;

uint64_t archiveSize(int links, int dofs, bool sphericalResidual)
{
	return kHeaderBytes + uint64_t(links) * (kLinkBytes + (sphericalResidual ? 24 : 0)) + uint64_t(dofs) * kDofBytes;
}

btConstraintStatus badArchive(const char* message)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_FORMAT, message);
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
	m_hasPartialSpherical = other.m_hasPartialSpherical;
	m_links = other.m_links;
	m_joints = other.m_joints;
	m_dofs = other.m_dofs;
	m_state = other.m_state;
	m_linkStates = other.m_linkStates;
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

btConstraintStatus btPhysXArticulation::setState(const btPhysXArticulationState& state)
{
	const btConstraintStatus status = evaluateState(state, m_linkStates);
	if (!status.isOk()) return status;
	if (&state != &m_state) m_state = state;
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
	const uint64_t size = archiveSize(getLinkCount(), getDofCount(), sphericalResidual);
	if (size > uint64_t(std::numeric_limits<int>::max())) return badArchive("articulation archive exceeds the byte array capacity");
	btAlignedObjectArray<unsigned char> next;
	next.reserve(int(size));
	btConstraintBinary::Writer writer(next);
	writer.u64(sphericalResidual ? kArchiveWithSphericalResidual : kArchiveMagic);
	writer.u64(m_id);
	writer.flag(m_fixedBase);
	writer.u64(getLinkCount());
	writer.u64(getDofCount());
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
	for (int i = 0; i < m_state.m_sphericalPositionResidual.size(); ++i)
		writer.vector(m_state.m_sphericalPositionResidual[i]);
	bytes = next;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulation::readBinary(const unsigned char* bytes, int size)
{
	if (!bytes || size < kHeaderBytes) return badArchive("truncated articulation archive header");
	btConstraintBinary::Reader reader(bytes, size);
	const uint64_t magic = reader.u64();
	const bool sphericalResidual = magic == kArchiveWithSphericalResidual;
	if (magic != kArchiveMagic && !sphericalResidual) return badArchive("invalid articulation archive version or magic");
	const uint64_t id = reader.u64();
	const bool fixedBase = reader.flag();
	const int links = reader.count((size - kHeaderBytes) / kLinkBytes);
	const int dofs = reader.count((size - kHeaderBytes) / kDofBytes);
	if (!reader.m_ok || !links || uint64_t(size) != archiveSize(links, dofs, sphericalResidual))
		return badArchive("invalid articulation archive counts or size");

	btPhysXArticulationState state;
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
	if (sphericalResidual)
	{
		state.m_sphericalPositionResidual.reserve(links);
		for (int i = 0; i < links && reader.m_ok; ++i)
			state.m_sphericalPositionResidual.push_back(reader.vector());
	}
	if (!reader.finished()) return badArchive("invalid articulation archive fields");
	const btConstraintStatus status = initialize(id, fixedBase, definitions, &state);
	if (status.m_code == BT_CONSTRAINT_INVALID_PARAMETER)
		return btConstraintStatus(BT_CONSTRAINT_INVALID_FORMAT, status.m_message, status.m_index);
	return status;
}
