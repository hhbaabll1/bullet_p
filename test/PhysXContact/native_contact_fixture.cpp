#include "native_contact_fixture.h"
#include "extended_contact_fixture.h"
#include "BulletDynamics/Dynamics/btPhysXTgsStep.h"
#include "PxArticulationReducedCoordinate.h"
#include "PxImmediateMode.h"
#include "PxMaterial.h"
#include "extensions/PxDefaultAllocator.h"
#include "geomutils/PxContactBuffer.h"
#include <vector>

using namespace physx;
using namespace physx::immediate;

static_assert(int(BT_PHYSX_CONTACT_DISABLE_FRICTION) == int(PxMaterialFlag::eDISABLE_FRICTION), "material flag mismatch");
static_assert(int(BT_PHYSX_CONTACT_DISABLE_STRONG_FRICTION) == int(PxMaterialFlag::eDISABLE_STRONG_FRICTION), "material flag mismatch");
static_assert(int(BT_PHYSX_CONTACT_ACCELERATION_SPRING) == int(PxMaterialFlag::eCOMPLIANT_ACCELERATION_SPRING), "material flag mismatch");
static_assert(int(BT_PHYSX_CONTACT_MAX_POINTS) == int(PxContactBuffer::MAX_CONTACTS), "contact capacity mismatch");

class NativeContactFixture::Allocator : public PxConstraintAllocator
{
	PxDefaultAllocator m_allocator;
	std::vector<void*> m_buffers;
	PxU8* allocate(PxU32 bytes)
	{
		void* pointer = m_allocator.allocate(bytes, "Contact fixture", __FILE__, __LINE__);
		if (pointer) m_buffers.push_back(pointer);
		return static_cast<PxU8*>(pointer);
	}
public:
	~Allocator() override
	{
		for (void* pointer : m_buffers) m_allocator.deallocate(pointer);
	}
	PxU8* reserveConstraintData(PxU32 bytes) override { return allocate(bytes); }
	PxU8* reserveFrictionData(PxU32 bytes) override { return allocate(bytes); }
};

namespace
{
PxVec3 toPx(const btVector3& value) { return PxVec3(float(value.x()), float(value.y()), float(value.z())); }
btVector3 fromPx(const PxVec3& value) { return btVector3(value.x, value.y, value.z); }

PxSolverContactDesc::BodyState bodyState(btPhysXContactBodyType type)
{
	if (type == BT_PHYSX_CONTACT_DYNAMIC) return PxSolverContactDesc::eDYNAMIC_BODY;
	if (type == BT_PHYSX_CONTACT_KINEMATIC) return PxSolverContactDesc::eKINEMATIC_BODY;
	if (type == BT_PHYSX_CONTACT_ARTICULATION) return PxSolverContactDesc::eARTICULATION;
	return PxSolverContactDesc::eSTATIC_BODY;
}

PxTransform toPx(const btTransform& value)
{
	const btQuaternion q = value.getRotation();
	return PxTransform(toPx(value.getOrigin()), PxQuat(float(q.x()), float(q.y()), float(q.z()), float(q.w())).getNormalized());
}

btTransform fromPx(const PxTransform& value)
{
	const PxQuat& q = value.q;
	return btTransform(btQuaternion(q.x, q.y, q.z, q.w), fromPx(value.p));
}

class ImmediateTree
{
	PxArticulationHandle m_handle;
	std::vector<PxArticulationLinkHandle> m_links;
public:
	ImmediateTree() : m_handle(0) {}
	~ImmediateTree() { if (m_handle) PxReleaseArticulation(m_handle); }
	PxArticulationHandle handle() const { return m_handle; }
	const PxArticulationLinkHandle& link(int index) const { return m_links[index]; }
	int count() const { return int(m_links.size()); }

	bool initialize(const ExtendedContactFixture::Link& endpoint, const btPhysXTgsStep& step)
	{
		const btPhysXArticulation& tree = *endpoint.m_tree;
		const btPhysXArticulationTgsInput& input = *endpoint.m_input;
		const int count = tree.getLinkCount();
		for (int i = 1; i < count; ++i)
			if (tree.getLink(i)->m_jointType != BT_CONSTRAINT_ART_FIXED && tree.getLink(i)->m_jointType != BT_CONSTRAINT_ART_PRISMATIC)
				return false;
		PxArticulationDataRC parameters = {};
		if (tree.hasFixedBase()) parameters.flags |= PxArticulationFlag::eFIX_BASE;
		const PxArticulationCookie cookie = PxBeginCreateArticulationRC(parameters);
		std::vector<PxArticulationLinkCookie> pending(count);
		const btPhysXArticulationState& state = tree.getState();
		const PxArticulationAxis::Enum axes[] = {PxArticulationAxis::eX, PxArticulationAxis::eY, PxArticulationAxis::eZ};
		for (int i = 0; i < count; ++i)
		{
			const btPhysXArticulationLinkDesc& src = *tree.getLink(i);
			PxArticulationLinkDataRC data;
			data.pose = toPx(tree.getLinkState(i)->m_comWorld);
			data.inverseMass = float(btScalar(1) / src.m_mass);
			data.inverseInertia = toPx(btVector3(1 / src.m_inertia.x(), 1 / src.m_inertia.y(), 1 / src.m_inertia.z()));
			data.linearDamping = data.angularDamping = 0;
			data.maxLinearVelocitySq = data.maxAngularVelocitySq = PX_MAX_F32;
			if (input.m_linkCfmScales.size()) data.cfmScale = float(input.m_linkCfmScales[i]);
			if (i > 0)
			{
				const btPhysXArticulationJointData& joint = *tree.getInboundJoint(i);
				data.inboundJoint.parentPose = toPx(joint.m_parentComPose);
				data.inboundJoint.childPose = toPx(joint.m_childComPose);
				data.inboundJoint.frictionCoefficient = 0;
				data.inboundJoint.type = joint.m_dofCount ? PxArticulationJointType::ePRISMATIC : PxArticulationJointType::eFIX;
				if (joint.m_dofCount)
				{
					const int d = joint.m_dofOffset;
					const PxArticulationAxis::Enum axis = axes[tree.getDof(d)->m_axis];
					data.inboundJoint.motion[axis] = PxArticulationMotion::eFREE;
					data.inboundJoint.jointPos[axis] = float(state.m_jointPosition[d]);
					data.inboundJoint.jointVel[axis] = float(state.m_jointVelocity[d]);
					if (input.m_armature.size()) data.inboundJoint.armature[axis] = float(input.m_armature[d]);
				}
			}
			pending[i] = PxAddArticulationLink(cookie, i ? &pending[src.m_parentIndex] : 0, data);
		}
		m_links.resize(count);
		m_handle = PxEndCreateArticulationRC(cookie, m_links.data(), PxU32(count));
		if (!m_handle) return false;
	if (!tree.hasFixedBase() || tree.getDofCount())
		{
			PxArticulationCache* cache = PxCreateArticulationCache(m_handle);
			if (!cache) return false;
		PxArticulationCacheFlags flags;
		if (tree.getDofCount())
		{
			std::vector<int> portOrder(count);
			for (int i = 0; i < count; ++i) portOrder[m_links[i].linkId] = i;
			int nativeDof = 0;
			for (int i = 1; i < count; ++i)
			{
				const btPhysXArticulationJointData& joint = *tree.getInboundJoint(portOrder[i]);
				for (int d = joint.m_dofOffset; d < joint.m_dofOffset + joint.m_dofCount; ++d, ++nativeDof)
				{
					cache->jointPosition[nativeDof] = float(state.m_jointPosition[d]);
					cache->jointVelocity[nativeDof] = float(state.m_jointVelocity[d]);
				}
			}
			flags |= PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY;
		}
		if (!tree.hasFixedBase())
		{
			cache->rootLinkData->worldLinVel = toPx(state.m_rootLinearVelocity);
			cache->rootLinkData->worldAngVel = toPx(state.m_rootAngularVelocity);
			flags |= PxArticulationCacheFlag::eROOT_VELOCITIES;
		}
		PxApplyArticulationCache(m_handle, *cache, flags);
			PxReleaseArticulationCache(*cache);
		}
		const float h = float(step.m_positionDt), dt = float(step.m_dt);
		PxComputeUnconstrainedVelocitiesTGS(m_handle, toPx(input.m_gravity), h, dt, 1.f / h, 1.f / dt, 1.f / float(input.m_lengthScale));
		return true;
	}

	bool read(btAlignedObjectArray<NativeContactBody>& out) const
	{
		out.resize(count());
		for (int i = 0; i < count(); ++i)
		{
			PxArticulationLinkDerivedDataRC data;
			if (!PxGetLinkData(m_links[i], data)) return false;
			out[i].m_pose = fromPx(data.pose);
			out[i].m_linearVelocity = fromPx(data.linearVelocity);
			out[i].m_angularVelocity = fromPx(data.angularVelocity);
		}
		return true;
	}
};

void constructBody(const btPhysXContactEndpoint& endpoint, const NativeContactBody& input, const PxTransform& pose, float dt,
	PxTGSSolverBodyVel& body, PxTGSSolverBodyTxInertia& inertia, PxTGSSolverBodyData& data)
{
	if (endpoint.m_type != BT_PHYSX_CONTACT_DYNAMIC)
	{
		PxConstructStaticSolverBodyTGS(pose, body, inertia, data);
		if (endpoint.m_type == BT_PHYSX_CONTACT_KINEMATIC)
		{
			// Kinematic motion enters the contact target during preparation.
			data.originalLinearVelocity = toPx(input.m_linearVelocity);
			data.originalAngularVelocity = toPx(input.m_angularVelocity);
		}
		data.penBiasClamp = -float(endpoint.m_maxDepenetrationVelocity);
		data.maxContactImpulse = float(endpoint.m_maxContactImpulse);
		return;
	}
	PxRigidBodyData rigid = {};
	rigid.linearVelocity = toPx(input.m_linearVelocity);
	rigid.angularVelocity = toPx(input.m_angularVelocity);
	rigid.invMass = float(input.m_inverseMass);
	rigid.invInertia = toPx(input.m_inverseInertia);
	rigid.body2World = pose;
	rigid.maxDepenetrationVelocity = float(endpoint.m_maxDepenetrationVelocity);
	rigid.maxContactImpulse = float(endpoint.m_maxContactImpulse);
	rigid.maxLinearVelocitySq = rigid.maxAngularVelocitySq = PX_MAX_F32;
	PxConstructSolverBodiesTGS(&rigid, &body, &inertia, &data, 1, PxVec3(0), dt);
}
}

NativeContactFixture::NativeContactFixture() : m_step(0), m_friction(0), m_frictionCount(0) {}
NativeContactFixture::~NativeContactFixture() {}

btConstraintStatus NativeContactFixture::solve(const btPhysXContactFrame& frame, const NativeContactBody (&initial)[2],
	btScalar dt, int positions, int velocities, NativeContactResult& result, const ExtendedContactFixture::Link* links)
{
	const btPhysXContactPairInput& input = frame.m_input;
	const btPhysXContactEndpoint& a = input.m_endpoints[0];
	const btPhysXContactEndpoint& b = input.m_endpoints[1];
	const bool isLink[] = {a.m_type == BT_PHYSX_CONTACT_ARTICULATION, b.m_type == BT_PHYSX_CONTACT_ARTICULATION};
	const bool isDynamic[] = {a.m_type == BT_PHYSX_CONTACT_DYNAMIC, b.m_type == BT_PHYSX_CONTACT_DYNAMIC};
	for (int i = 0; i < 2; ++i)
		if (isLink[i] != bool(links && links[i].m_tree) || (isLink[i] &&
			(!links[i].m_input || links[i].m_index < 0 || links[i].m_index >= links[i].m_tree->getLinkCount())))
			return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, "native contact fixture link identity mismatch", i);
	if (!isLink[0] && !isLink[1] && !isDynamic[0] && !isDynamic[1])
		return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "native fixture requires a responding endpoint");
	if (!input.m_step || input.m_points.size() > BT_PHYSX_CONTACT_MAX_POINTS || !(dt > 0) || !btConstraintScalarFinite(dt) ||
		!btPhysXTgsValidIterationCounts(positions, velocities) || velocities == 0)
		return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, "invalid native contact fixture input");

	const btPhysXTgsStep step(dt, positions, velocities);
	const float h = float(step.m_positionDt);
	PxTGSSolverBodyVel bodies[2] = {};
	PxTGSSolverBodyTxInertia inertias[2] = {};
	PxTGSSolverBodyData data[2] = {};
	// The SDK body pool starts with the dynamic bodies. Keep the input order in the contact descriptor.
	const int slotA = !isDynamic[0] && isDynamic[1] ? 1 : 0;
	const int slotB = 1 - slotA;
	const int slots[] = {slotA, slotB};
	PxTransform poses[2];
	ImmediateTree trees[2];
	ImmediateTree* endpointTrees[2] = {0, 0};
	PxArticulationHandle handles[2];
	PxU32 treeCount = 0;
	int maxLinks = 0;
	for (int i = 0; i < 2; ++i)
	{
		const int slot = slots[i];
		if (isLink[i])
		{
			if (i == 1 && isLink[0] && links[0].m_tree == links[1].m_tree)
				endpointTrees[i] = endpointTrees[0];
			else
			{
				if (!trees[i].initialize(links[i], step))
					return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "could not initialize native fixture tree", i);
				endpointTrees[i] = &trees[i];
				handles[treeCount++] = trees[i].handle();
				maxLinks = btMax(maxLinks, trees[i].count());
			}
			poses[slot] = toPx(links[i].m_tree->getLinkState(links[i].m_index)->m_comWorld);
		}
		else
		{
			poses[slot] = toPx(initial[i].m_pose);
			constructBody(input.m_endpoints[i], initial[i], poses[slot], float(dt), bodies[slot], inertias[slot], data[slot]);
		}
	}
	const PxU32 dynamics = PxU32(isDynamic[0]) + PxU32(isDynamic[1]);
	PxSolverConstraintDesc unordered = {};
	unordered.tgsBodyA = &bodies[slotA];
	unordered.tgsBodyB = &bodies[slotB];
	unordered.bodyADataIndex = PxU32(slotA);
	unordered.bodyBDataIndex = PxU32(slotB);
	unordered.linkIndexA = unordered.linkIndexB = PxSolverConstraintDesc::RIGID_BODY;
	if (endpointTrees[0])
	{
		unordered.articulationA = endpointTrees[0]->handle();
		unordered.linkIndexA = endpointTrees[0]->link(links[0].m_index).linkId;
	}
	if (endpointTrees[1])
	{
		unordered.articulationB = endpointTrees[1]->handle();
		unordered.linkIndexB = endpointTrees[1]->link(links[1].m_index).linkId;
	}
	unordered.constraintType = PxSolverConstraintDesc::eCONTACT_CONSTRAINT;
	PxConstraintBatchHeader batch = {};
	PxSolverConstraintDesc ordered = {};
	const PxU32 batchCount = input.m_points.size() ? 1 : 0;
	if (batchCount && PxBatchConstraintsTGS(&unordered, 1, bodies, dynamics, &batch, &ordered, handles, treeCount) != 1)
		return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "could not batch native contact");

	PxContactBuffer buffer;
	buffer.count = PxU32(input.m_points.size());
	float impulses[BT_PHYSX_CONTACT_MAX_POINTS] = {};
	for (PxU32 i = 0; i < buffer.count; ++i)
	{
		const btPhysXContactPoint& point = input.m_points[int(i)];
		PxContactPoint& dst = buffer.contacts[i];
		dst.point = toPx(point.m_position);
		dst.normal = toPx(point.m_normal);
		dst.targetVel = toPx(point.m_targetVelocity);
		dst.separation = float(point.m_separation);
		dst.maxImpulse = float(point.m_maxImpulse);
		dst.staticFriction = float(point.m_material.m_staticFriction);
		dst.dynamicFriction = float(point.m_material.m_dynamicFriction);
		dst.restitution = float(point.m_material.m_restitution);
		dst.damping = float(point.m_material.m_damping);
		dst.materialFlags = PxU8(point.m_material.m_flags);
		dst.internalFaceIndex1 = point.m_faceIndex[1];
	}
	const bool seeded = batchCount && m_friction && !input.m_disableStrongFriction && m_key == frame.m_key &&
		input.m_step > m_step && input.m_step - m_step == 1;
	PxTGSSolverContactDesc contact = {};
	contact.invMassScales.linear0 = float(a.m_inverseMassScale);
	contact.invMassScales.angular0 = float(a.m_inverseInertiaScale);
	contact.invMassScales.linear1 = float(b.m_inverseMassScale);
	contact.invMassScales.angular1 = float(b.m_inverseInertiaScale);
	contact.desc = &ordered;
	contact.body0 = endpointTrees[0] ? reinterpret_cast<const PxTGSSolverBodyVel*>(endpointTrees[0]->handle()) : &bodies[slotA];
	contact.body1 = endpointTrees[1] ? reinterpret_cast<const PxTGSSolverBodyVel*>(endpointTrees[1]->handle()) : &bodies[slotB];
	contact.body0TxI = &inertias[slotA];
	contact.body1TxI = &inertias[slotB];
	contact.bodyData0 = &data[slotA];
	contact.bodyData1 = &data[slotB];
	contact.bodyFrame0 = poses[slotA];
	contact.bodyFrame1 = poses[slotB];
	contact.bodyState0 = bodyState(a.m_type);
	contact.bodyState1 = bodyState(b.m_type);
	contact.frictionPtr = seeded ? m_friction : 0;
	contact.frictionCount = seeded ? m_frictionCount : 0;
	contact.contacts = buffer.contacts;
	contact.numContacts = buffer.count;
	contact.hasMaxImpulse = true;  // Every point in the common frame now has a resolved cap.
	contact.disableStrongFriction = input.m_disableStrongFriction;
	contact.restDistance = float(frame.m_restDistance);
	contact.maxCCDSeparation = float(input.m_maxCCDSeparation);
	contact.contactForces = impulses;
	contact.maxImpulse = float(frame.m_maxImpulse);
	contact.torsionalPatchRadius = float(frame.m_torsionalPatchRadius);
	contact.minTorsionalPatchRadius = float(frame.m_minTorsionalPatchRadius);
	contact.offsetSlop = float(frame.m_offsetSlop);

	std::unique_ptr<Allocator> nextMemory(new Allocator);
	const btPhysXContactSolverParameters& p = input.m_parameters;
	if (batchCount && (!PxCreateContactConstraintsTGS(&batch, 1, &contact, *nextMemory, 1.f / h, 1.f / float(dt),
			-float(p.m_bounceThresholdVelocity), float(p.m_frictionOffsetThreshold), float(p.m_frictionCorrelationDistance)) ||
		!ordered.constraint))
		return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED, "native TGS did not prepare a contact block");
	// Scalar writeback indexes from zero for each patch.
	PxVec3 friction[2] = {PxVec3(PX_MAX_F32), PxVec3(PX_MAX_F32)};
	if (contact.frictionCount == 1) ordered.writeBackFriction = friction;
	std::vector<PxSpatialVector> articulationScratch(maxLinks);
	PxSolveConstraintsTGS(&batch, batchCount, &ordered, bodies, inertias, dynamics, PxU32(positions), PxU32(velocities), h, 1.f / h,
		treeCount, handles, 0, articulationScratch.data());
	PxIntegrateSolverBodiesTGS(bodies, inertias, poses, dynamics, float(dt));
	for (PxU32 i = 0; i < treeCount; ++i) PxUpdateArticulationBodiesTGS(handles[i], float(dt));

	NativeContactResult next;
	for (int i = 0; i < 2; ++i)
	{
		if (endpointTrees[i])
		{
			if (!endpointTrees[i]->read(next.m_treeLinks[i]))
				return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME, "could not read native fixture links", i);
			next.m_bodies[i] = next.m_treeLinks[i][links[i].m_index];
			continue;
		}
		next.m_bodies[i] = initial[i];
		const int slot = slots[i];
		if (PxU32(slot) >= dynamics) continue;
		next.m_bodies[i].m_pose = fromPx(poses[slot]);
		next.m_bodies[i].m_linearVelocity = fromPx(bodies[slot].linearVelocity);
		next.m_bodies[i].m_angularVelocity = fromPx(bodies[slot].angularVelocity);
	}
	for (PxU32 i = 0; i < buffer.count; ++i) next.m_normalImpulses.push_back(impulses[i]);
	for (int i = 0; i < 2 && friction[i].x != PX_MAX_F32; ++i) next.m_frictionImpulses.push_back(fromPx(friction[i]));
	next.m_frictionPatchCount = contact.frictionCount;
	next.m_constraintBytes = 16 * ordered.constraintLengthOver16;
	next.m_seededFrictionCache = seeded;
	m_memory.swap(nextMemory);
	m_friction = contact.frictionPtr;
	m_frictionCount = contact.frictionCount;
	m_step = input.m_step;
	m_key = frame.m_key;
	result = next;
	return btConstraintStatus();
}
