#include "articulation_state_fixture.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationTgs.h"
#include "PxPhysicsAPI.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
using namespace physx;
const double kTolerance = 2e-5;

PxVec3 toPx(const btVector3& v) { return PxVec3(float(v.x()), float(v.y()), float(v.z())); }
PxTransform toPx(const btTransform& t)
{
	const btQuaternion q = t.getRotation().normalized();
	return PxTransform(toPx(t.getOrigin()), PxQuat(float(q.x()), float(q.y()), float(q.z()), float(q.w())).getNormalized());
}

double error(const btVector3& a, const PxVec3& b)
{
	const double difference = (a - btVector3(b.x, b.y, b.z)).length();
	return std::isfinite(difference) ? difference : std::numeric_limits<double>::infinity();
}

struct Errors
{
	double position, basis, linear, angular, coordinate;
	Errors() : position(0), basis(0), linear(0), angular(0), coordinate(0) {}
	void pose(const btTransform& bt, const PxTransform& px)
	{
		position = std::max(position, error(bt.getOrigin(), px.p));
		for (int axis = 0; axis < 3; ++axis)
		{
			PxVec3 unit(0);
			unit[axis] = 1;
			basis = std::max(basis, error(bt.getBasis().getColumn(axis), px.q.rotate(unit)));
		}
	}
	void joint(btScalar bt, PxReal px)
	{
		const double difference = std::fabs(double(bt) - double(px));
		coordinate = std::max(coordinate, std::isfinite(difference) ? difference : std::numeric_limits<double>::infinity());
	}
	bool report(double limit = kTolerance, const char* prefix = "") const
	{
		std::cout << std::setprecision(9) << prefix << "max_pose_position=" << position << " max_pose_basis=" << basis
			<< " max_linear_velocity=" << linear << " max_angular_velocity=" << angular
			<< " max_joint_coordinate=" << coordinate << " limit=" << limit << '\n';
		return position <= limit && basis <= limit && linear <= limit && angular <= limit && coordinate <= limit;
	}
};

class Sdk
{
	PxDefaultAllocator m_allocator;
	PxDefaultErrorCallback m_error;
	PxFoundation* m_foundation;
	PxDefaultCpuDispatcher* m_dispatcher;
public:
	PxPhysics* m_physics;
	PxScene* m_scene;
	PxArticulationReducedCoordinate* m_tree;
	PxArticulationCache* m_cache;
	Sdk() : m_foundation(0), m_dispatcher(0), m_physics(0), m_scene(0), m_tree(0), m_cache(0) {}
	~Sdk()
	{
		if (m_cache) m_cache->release();
		if (m_tree) m_tree->release();
		if (m_scene) m_scene->release();
		if (m_dispatcher) m_dispatcher->release();
		if (m_physics) m_physics->release();
		if (m_foundation) m_foundation->release();
	}
	bool initialize(bool fixedBase, const btPhysXArticulationTgsInput* input)
	{
		m_foundation = PxCreateFoundation(PX_PHYSICS_VERSION, m_allocator, m_error);
		CHECK(m_foundation);
		PxTolerancesScale scale;
		if (input) scale.length = float(input->m_lengthScale);
		m_physics = PxCreatePhysics(PX_PHYSICS_VERSION, *m_foundation, scale, false);
		CHECK(m_physics);
		m_dispatcher = PxDefaultCpuDispatcherCreate(1);
		CHECK(m_dispatcher);
		PxSceneDesc descriptor(m_physics->getTolerancesScale());
		descriptor.cpuDispatcher = m_dispatcher;
		descriptor.filterShader = PxDefaultSimulationFilterShader;
		descriptor.solverType = PxSolverType::eTGS;
		if (input)
		{
			descriptor.gravity = toPx(input->m_gravity);
			if (input->m_externalForcesEveryPositionIteration)
				descriptor.flags |= PxSceneFlag::eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS;
		}
		m_scene = m_physics->createScene(descriptor);
		CHECK(m_scene);
		m_tree = m_physics->createArticulationReducedCoordinate();
		CHECK(m_tree);
		m_tree->setArticulationFlag(PxArticulationFlag::eFIX_BASE, fixedBase);
		if (input)
		{
			m_tree->setSleepThreshold(0);
			m_tree->setSolverIterationCounts(input->m_positionIterations, input->m_velocityIterations);
			m_tree->setArticulationFlag(PxArticulationFlag::eDRIVE_LIMITS_ARE_FORCES, input->m_driveLimitsAreForces);
		}
		return true;
	}
};

PxArticulationAxis::Enum nativeAxis(btConstraintAxis axis)
{
	const PxArticulationAxis::Enum axes[] = {PxArticulationAxis::eX, PxArticulationAxis::eY, PxArticulationAxis::eZ,
		PxArticulationAxis::eTWIST, PxArticulationAxis::eSWING1, PxArticulationAxis::eSWING2};
	return axes[axis];
}

PxArticulationJointType::Enum nativeType(btConstraintArticulationJointType type)
{
	const PxArticulationJointType::Enum types[] = {PxArticulationJointType::eFIX, PxArticulationJointType::ePRISMATIC,
		PxArticulationJointType::eREVOLUTE, PxArticulationJointType::eREVOLUTE_UNWRAPPED, PxArticulationJointType::eSPHERICAL};
	return types[type];
}

void applyJointState(const btPhysXArticulation& tree, const std::vector<PxArticulationLink*>& links,
	const btPhysXArticulationState& state)
{
	for (int i = 0; i < tree.getDofCount(); ++i)
	{
		const btPhysXArticulationDof& dof = *tree.getDof(i);
		PxArticulationJointReducedCoordinate& joint = *links[dof.m_linkIndex]->getInboundJoint();
		joint.setJointPosition(nativeAxis(dof.m_axis), float(state.m_jointPosition[i]));
		joint.setJointVelocity(nativeAxis(dof.m_axis), float(state.m_jointVelocity[i]));
	}
}

PxU32 nativeDofOffset(const PxArticulationLink& link, const std::vector<PxArticulationLink*>& links)
{
	PxU32 offset = 0;
	for (size_t i = 1; i < links.size(); ++i)
		if (links[i]->getLinkIndex() < link.getLinkIndex()) offset += links[i]->getInboundJointDof();
	return offset;
}

PxU32 nativeDofIndex(const btPhysXArticulation& tree, int dof, const std::vector<PxArticulationLink*>& links)
{
	const int link = tree.getDof(dof)->m_linkIndex;
	return nativeDofOffset(*links[link], links) + PxU32(dof - tree.getInboundJoint(link)->m_dofOffset);
}

bool compare(Sdk& sdk, const btPhysXArticulation& tree, const std::vector<PxArticulationLink*>& links, Errors& errors,
	const btAlignedObjectArray<btSpatialMotionVector>* frozenVelocities = 0)
{
	const btPhysXArticulationState& state = tree.getState();
	CHECK(sdk.m_tree->getNbLinks() == PxU32(tree.getLinkCount()));
	CHECK(sdk.m_tree->getDofs() == PxU32(tree.getDofCount()));
	CHECK(sdk.m_tree->getArticulationFlags().isSet(PxArticulationFlag::eFIX_BASE) == tree.hasFixedBase());
	if (sdk.m_cache)
		sdk.m_tree->copyInternalStateToCache(*sdk.m_cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
	for (int i = 0; i < tree.getLinkCount(); ++i)
	{
		const PxArticulationLink& pxLink = *links[i];
		const btPhysXArticulationLinkDesc& link = *tree.getLink(i);
		const btPhysXArticulationLinkState& kinematics = *tree.getLinkState(i);
		const PxTransform actor = pxLink.getGlobalPose();
		errors.pose(kinematics.m_actorWorld, actor);
		errors.pose(kinematics.m_comWorld, actor.transform(pxLink.getCMassLocalPose()));
		const btVector3& linear = frozenVelocities ? (*frozenVelocities)[i].getLinear() : kinematics.m_linearVelocity;
		const btVector3& angular = frozenVelocities ? (*frozenVelocities)[i].getAngular() : kinematics.m_angularVelocity;
		errors.linear = std::max(errors.linear, error(linear, pxLink.getLinearVelocity()));
		errors.angular = std::max(errors.angular, error(angular, pxLink.getAngularVelocity()));
		CHECK(std::fabs(double(link.m_mass) - double(pxLink.getMass())) < kTolerance);
		CHECK(error(link.m_inertia, pxLink.getMassSpaceInertiaTensor()) < kTolerance);
		const btPhysXArticulationJointData* joint = tree.getInboundJoint(i);
		if (!joint)
		{
			CHECK(pxLink.getInboundJoint() == 0);
			continue;
		}
		const PxArticulationJointReducedCoordinate& pxJoint = *pxLink.getInboundJoint();
		CHECK(pxLink.getInboundJointDof() == PxU32(joint->m_dofCount));
		CHECK(pxJoint.getJointType() == nativeType(link.m_jointType));
		errors.pose(link.m_parentPose, pxJoint.getParentPose());
		errors.pose(link.m_childPose, pxJoint.getChildPose());
		for (int axis = 0; axis < 6; ++axis)
		{
			const PxArticulationAxis::Enum pxAxis = nativeAxis(btConstraintAxis(axis));
			const int dof = tree.getDofIndex(i, btConstraintAxis(axis));
			const PxArticulationMotion::Enum motion[] = {PxArticulationMotion::eLOCKED, PxArticulationMotion::eLIMITED, PxArticulationMotion::eFREE};
			CHECK(pxJoint.getMotion(pxAxis) == motion[link.m_motion[axis]]);
			if (dof < 0) continue;
			errors.joint(state.m_jointPosition[dof], pxJoint.getJointPosition(pxAxis));
			errors.joint(state.m_jointVelocity[dof], pxJoint.getJointVelocity(pxAxis));
			const PxU32 nativeOffset = nativeDofIndex(tree, dof, links);
			CHECK(sdk.m_cache && nativeOffset < sdk.m_tree->getDofs());
			errors.joint(state.m_jointPosition[dof], sdk.m_cache->jointPosition[nativeOffset]);
			errors.joint(state.m_jointVelocity[dof], sdk.m_cache->jointVelocity[nativeOffset]);
		}
	}
	return true;
}

PxArticulationTendonLimit nativeTendonLimit(const btPhysXArticulationTendonLength& length)
{
	const PxArticulationTendonLimit bounds = {float(length.m_lower), float(length.m_upper)};
	return bounds;
}

void setNativeSpring(PxArticulationTendon& tendon, const btPhysXArticulationTendonSpring& parameters)
{
	tendon.setStiffness(float(parameters.m_stiffness));
	tendon.setDamping(float(parameters.m_damping));
	tendon.setLimitStiffness(float(parameters.m_limitStiffness));
	tendon.setOffset(float(parameters.m_offset));
}

bool setupNativeCouplings(Sdk& sdk, const btPhysXArticulationCouplings& definitions, const std::vector<PxArticulationLink*>& links)
{
	for (const btPhysXArticulationSpatialTendon& definition : definitions.m_spatialTendons)
	{
		PxArticulationSpatialTendon* tendon = sdk.m_tree->createSpatialTendon();
		CHECK(tendon);
		setNativeSpring(*tendon, definition.m_spring);
		std::vector<PxArticulationAttachment*> attachments;
		for (int j = 0; j < definition.m_attachments.size(); ++j)
		{
			const btPhysXArticulationAttachment& node = definition.m_attachments[j];
			PxArticulationAttachment* attachment = tendon->createAttachment(node.m_parent >= 0 ? attachments[node.m_parent] : 0,
				float(node.m_coefficient), toPx(node.m_offset), links[node.m_link]);
			CHECK(attachment);
			if (node.m_offsetFrame == BT_CONSTRAINT_COM_FRAME) attachment->setRelativeOffset(toPx(node.m_offset));
			attachments.push_back(attachment);
		}
		for (int j = 1; j < definition.m_attachments.size(); ++j)
			if (attachments[j]->isLeaf())
			{
				const btPhysXArticulationTendonLength& length = definition.m_attachments[j].m_length;
				attachments[j]->setRestLength(float(length.m_restLength));
				if (length.m_lower <= length.m_upper) attachments[j]->setLimitParameters(nativeTendonLimit(length));
			}
	}
	for (const btPhysXArticulationFixedTendon& definition : definitions.m_fixedTendons)
	{
		PxArticulationFixedTendon* tendon = sdk.m_tree->createFixedTendon();
		CHECK(tendon);
		setNativeSpring(*tendon, definition.m_spring);
		tendon->setRestLength(float(definition.m_length.m_restLength));
		if (definition.m_length.m_lower <= definition.m_length.m_upper) tendon->setLimitParameters(nativeTendonLimit(definition.m_length));
		std::vector<PxArticulationTendonJoint*> joints;
		for (int j = 0; j < definition.m_joints.size(); ++j)
		{
			const btPhysXArticulationTendonJoint& node = definition.m_joints[j];
			PxArticulationTendonJoint* joint = tendon->createTendonJoint(node.m_parent >= 0 ? joints[node.m_parent] : 0,
				nativeAxis(node.m_joint.m_axis), float(node.m_coefficient), float(node.m_recipCoefficient), links[node.m_joint.m_link]);
			CHECK(joint);
			joints.push_back(joint);
		}
	}
	for (int i = 0; i < definitions.m_mimicJoints.size(); ++i)
	{
		const btPhysXArticulationMimicJoint& joint = definitions.m_mimicJoints[i];
		CHECK(sdk.m_tree->createMimicJoint(*links[joint.m_a.m_link]->getInboundJoint(), nativeAxis(joint.m_a.m_axis),
			*links[joint.m_b.m_link]->getInboundJoint(), nativeAxis(joint.m_b.m_axis), float(joint.m_ratio), float(joint.m_offset),
			float(joint.m_naturalFrequency), float(joint.m_dampingRatio)));
	}
	return true;
}

bool setupTree(Sdk& sdk, const btPhysXArticulation& tree, const btAlignedObjectArray<btPhysXArticulationLinkDesc>& definitions,
	std::vector<PxArticulationLink*>& links, const btPhysXArticulationTgsInput* input = 0, bool useSdkJointDefaults = false)
{
	const btPhysXArticulationState& state = tree.getState();
	CHECK(sdk.initialize(tree.hasFixedBase(), input));
	for (int i = 0; i < definitions.size(); ++i)
	{
		const btPhysXArticulationLinkDesc& desc = definitions[i];
		const PxTransform pose = i == 0 ? toPx(state.m_rootPose) : PxTransform(PxVec3(-4, 8, 9));
		PxArticulationLink* link = sdk.m_tree->createLink(i == 0 ? 0 : links[desc.m_parentIndex], pose);
		CHECK(link);
		links.push_back(link);
		link->setMass(float(desc.m_mass));
		link->setMassSpaceInertiaTensor(toPx(desc.m_inertia));
		link->setCMassLocalPose(toPx(desc.m_comLocalPose));
		if (input)
		{
			link->setLinearDamping(0);
			link->setAngularDamping(0);
			link->setMaxLinearVelocity(10000);
			link->setMaxAngularVelocity(10000);
			if (input->m_linkCfmScales.size()) link->setCfmScale(float(input->m_linkCfmScales[i]));
		}
		if (i == 0) continue;
		PxArticulationJointReducedCoordinate& joint = *link->getInboundJoint();
		joint.setJointType(nativeType(desc.m_jointType));
		joint.setParentPose(toPx(desc.m_parentPose));
		joint.setChildPose(toPx(desc.m_childPose));
		const bool configureJoint = input && !useSdkJointDefaults;
		const btPhysXArticulationJointParameters* parameters = configureJoint ? tree.getJointParameters(i) : 0;
		if (configureJoint) joint.setFrictionCoefficient(parameters ? float(parameters->m_frictionCoefficient) : 0.f);
		for (int axis = 0; axis < 6; ++axis)
		{
			const PxArticulationAxis::Enum native = nativeAxis(btConstraintAxis(axis));
			if (configureJoint) joint.setMaxJointVelocity(native, parameters ? float(parameters->m_axes[axis].m_maxVelocity) : 10000.f);
			if (desc.m_motion[axis] == BT_CONSTRAINT_LOCKED) continue;
			joint.setMotion(native, desc.m_motion[axis] == BT_CONSTRAINT_LIMITED ?
				PxArticulationMotion::eLIMITED : PxArticulationMotion::eFREE);
			if (input)
			{
				if (input->m_armature.size()) joint.setArmature(native, float(input->m_armature[tree.getDofIndex(i, btConstraintAxis(axis))]));
				if (!parameters) continue;
				const btPhysXArticulationJointAxisParameters& p = parameters->m_axes[axis];
				joint.setLimitParams(native, PxArticulationLimit(float(p.m_lower), float(p.m_upper)));
				const PxArticulationDriveType::Enum driveTypes[] = {PxArticulationDriveType::eNONE, PxArticulationDriveType::eFORCE,
					PxArticulationDriveType::eACCELERATION};
				PxArticulationDrive drive(float(p.m_stiffness), float(p.m_damping), float(p.m_maxForce), driveTypes[p.m_driveType]);
				drive.envelope.maxEffort = float(p.m_envelope.m_maxEffort);
				drive.envelope.maxActuatorVelocity = float(p.m_envelope.m_maxActuatorVelocity);
				drive.envelope.speedEffortGradient = float(p.m_envelope.m_speedEffortGradient);
				drive.envelope.velocityDependentResistance = float(p.m_envelope.m_velocityDependentResistance);
				joint.setDriveParams(native, drive);
				joint.setDriveTarget(native, float(p.m_targetPosition));
				joint.setDriveVelocity(native, float(p.m_targetVelocity));
				joint.setFrictionParams(native, PxJointFrictionParams(float(p.m_staticFrictionEffort),
					float(p.m_dynamicFrictionEffort), float(p.m_viscousFrictionCoefficient)));
			}
		}
	}
	CHECK(setupNativeCouplings(sdk, tree.getCouplings(), links));
	applyJointState(tree, links, state);
	sdk.m_tree->setRootLinearVelocity(toPx(state.m_rootLinearVelocity));
	sdk.m_tree->setRootAngularVelocity(toPx(state.m_rootAngularVelocity));
	CHECK(sdk.m_scene->addArticulation(*sdk.m_tree));
	// Compare the coherent link state after the native API publishes the initial coordinates.
	sdk.m_tree->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
	if (tree.getDofCount())
	{
		sdk.m_cache = sdk.m_tree->createCache();
		CHECK(sdk.m_cache);
	}
	return true;
}

void makeFixed(btAlignedObjectArray<btPhysXArticulationLinkDesc>& definitions)
{
	for (int i = 1; i < definitions.size(); ++i)
	{
		definitions[i].m_jointType = BT_CONSTRAINT_ART_FIXED;
		for (int axis = 0; axis < 6; ++axis) definitions[i].m_motion[axis] = BT_CONSTRAINT_LOCKED;
	}
}

bool run(const std::string& scenario)
{
	const bool rotational = scenario == "angular_state_fixed" || scenario == "angular_state_floating";
	const bool fixedBase = scenario == "fixed" || scenario == "fixed_state_write" || scenario == "angular_state_fixed";
	btAlignedObjectArray<btPhysXArticulationLinkDesc> definitions = rotational ?
		ArticulationStateFixture::rotationalBranch() : ArticulationStateFixture::branch();
	if (scenario == "root") definitions.resize(1);
	if (scenario == "fixed_links") makeFixed(definitions);
	const int dofs = scenario == "root" || scenario == "fixed_links" ? 0 : 3;
	btPhysXArticulationState state = rotational ? ArticulationStateFixture::rotationalState(!fixedBase, 1) :
		ArticulationStateFixture::state(dofs, !fixedBase, 1);
	btPhysXArticulation tree;
	CHECK(tree.initialize(902, fixedBase, definitions, &state).isOk());
	Sdk sdk;
	std::vector<PxArticulationLink*> links;
	CHECK(setupTree(sdk, tree, definitions, links));
	Errors errors;
	CHECK(compare(sdk, tree, links, errors));
	for (int sample = 2; sample <= 4; ++sample)
	{
		state = rotational ? ArticulationStateFixture::rotationalState(!fixedBase, sample) :
			ArticulationStateFixture::state(dofs, !fixedBase || scenario == "fixed_state_write", sample);
		CHECK(tree.setState(state).isOk());
		sdk.m_tree->setRootGlobalPose(toPx(state.m_rootPose));
		sdk.m_tree->setRootLinearVelocity(toPx(state.m_rootLinearVelocity));
		sdk.m_tree->setRootAngularVelocity(toPx(state.m_rootAngularVelocity));
		applyJointState(tree, links, state);
		sdk.m_tree->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
		CHECK(compare(sdk, tree, links, errors));
	}
	return errors.report();
}

bool solveDense(std::vector<double> matrix, std::vector<double>& vector)
{
	const size_t n = vector.size();
	for (size_t i = 0; i < n; ++i)
	{
		const double pivot = matrix[i * n + i];
		CHECK(pivot > 0 && std::isfinite(pivot));
		for (size_t row = i + 1; row < n; ++row)
		{
			const double multiplier = matrix[row * n + i] / pivot;
			for (size_t j = i + 1; j < n; ++j) matrix[row * n + j] -= multiplier * matrix[i * n + j];
			vector[row] -= multiplier * vector[i];
		}
	}
	for (size_t i = n; i-- > 0; )
	{
		for (size_t j = i + 1; j < n; ++j) vector[i] -= matrix[i * n + j] * vector[j];
		vector[i] /= matrix[i * n + i];
		CHECK(std::isfinite(vector[i]));
	}
	return true;
}

bool runResponse(bool fixedBase, bool rotational = false)
{
	const btAlignedObjectArray<btPhysXArticulationLinkDesc> definitions = rotational ?
		ArticulationStateFixture::rotationalBranch() : ArticulationStateFixture::freeBranch();
	const btPhysXArticulationState state = rotational ? ArticulationStateFixture::rotationalState(!fixedBase, 2) :
		ArticulationStateFixture::state(3, !fixedBase, 2);
	btPhysXArticulation tree;
	CHECK(tree.initialize(903, fixedBase, definitions, &state).isOk());
	btPhysXArticulationTgsInput input;
	if (rotational)
	{
		for (int d = 0; d < tree.getDofCount(); ++d) input.m_armature.push_back(btScalar(.16 + .11 * d));
	}
	else
	{
		input.m_armature.push_back(btScalar(.21));
		input.m_armature.push_back(btScalar(.43));
		input.m_armature.push_back(btScalar(.16));
	}
	Sdk sdk;
	std::vector<PxArticulationLink*> links;
	CHECK(setupTree(sdk, tree, definitions, links, &input));
	sdk.m_tree->commonInit();
	PxU32 rows = 0, cols = 0;
	sdk.m_tree->computeMassMatrix(*sdk.m_cache);
	sdk.m_tree->computeDenseJacobian(*sdk.m_cache, rows, cols);
	const int baseDofs = fixedBase ? 0 : 6;
	CHECK(cols == PxU32(baseDofs + tree.getDofCount()));
	CHECK(rows == PxU32(6 * (tree.getLinkCount() - (fixedBase ? 1 : 0))));
	const PxReal* jacobian = sdk.m_cache->denseJacobian;
	std::vector<double> mass(sdk.m_cache->massMatrix, sdk.m_cache->massMatrix + cols * cols);
	// The SDK's CRB query returns link inertia. The TGS elimination adds armature to S^T I S.
	for (int i = 0; i < tree.getDofCount(); ++i)
	{
		const btPhysXArticulationDof& dof = *tree.getDof(i);
		const PxArticulationLink& link = *links[dof.m_linkIndex];
		const PxU32 index = baseDofs + nativeDofIndex(tree, i, links);
		mass[index * cols + index] += link.getInboundJoint()->getArmature(nativeAxis(dof.m_axis));
	}
	btPhysXArticulationResponse factor;
	CHECK(factor.prepare(tree, input.m_armature).isOk());
	double maximum = 0;
	// A unit wrench on each link component and a multiple-end mixed wrench.
	for (int sample = 0; sample <= 6 * tree.getLinkCount(); ++sample)
	{
		btAlignedObjectArray<btSpatialForceVector> impulses;
		impulses.resize(tree.getLinkCount());
		btAlignedObjectArray<btScalar> jointImpulses;
		jointImpulses.resize(tree.getDofCount(), btScalar(0));
		if (sample == 6 * tree.getLinkCount())
		{
			impulses[2].setVector(btVector3(-.3, .5, .2), btVector3(.25, .6, -.4));
			impulses[3].setVector(btVector3(.3, -.5, -.2), btVector3(-.25, -.6, .4));
			if (rotational)
			{
				for (int d = 0; d < tree.getDofCount(); ++d) jointImpulses[d] = btScalar(.14 - .24 * d);
			}
			else
			{
				jointImpulses[0] = btScalar(.14);
				jointImpulses[2] = btScalar(-.34);
			}
		}
		else
		{
			btVector3 value(0, 0, 0);
			value[sample % 3] = 1;
			btSpatialForceVector& link = impulses[sample / 6];
			if (sample % 6 < 3) link.setLinear(value);
			else link.setAngular(value);
		}
		btPhysXArticulationVelocityDelta delta;
		CHECK(factor.computeImpulseResponse(impulses, jointImpulses, delta).isOk());
		std::vector<double> generalized(cols, 0);
		for (int i = fixedBase ? 1 : 0; i < tree.getLinkCount(); ++i)
		{
			const PxU32 row = 6 * (links[i]->getLinkIndex() - (fixedBase ? 1 : 0));
			for (PxU32 j = 0; j < cols; ++j)
				for (PxU32 axis = 0; axis < 3; ++axis)
					generalized[j] += jacobian[(row + axis) * cols + j] * impulses[i].getLinear()[axis] +
						jacobian[(row + axis + 3) * cols + j] * impulses[i].getAngular()[axis];
		}
		for (int i = 0; i < tree.getDofCount(); ++i)
			generalized[baseDofs + nativeDofIndex(tree, i, links)] += jointImpulses[i];
		CHECK(solveDense(mass, generalized));
		for (int i = 0; i < tree.getDofCount(); ++i)
		{
			const double expected = generalized[baseDofs + nativeDofIndex(tree, i, links)];
			maximum = std::max(maximum, std::fabs(expected - delta.m_joints[i]));
		}
		for (int i = fixedBase ? 1 : 0; i < tree.getLinkCount(); ++i)
		{
			const PxU32 row = 6 * (links[i]->getLinkIndex() - (fixedBase ? 1 : 0));
			for (PxU32 axis = 0; axis < 6; ++axis)
			{
				double expected = 0;
				for (PxU32 j = 0; j < cols; ++j) expected += jacobian[(row + axis) * cols + j] * generalized[j];
				const btScalar actual = axis < 3 ? delta.m_links[i].getLinear()[axis] : delta.m_links[i].getAngular()[axis - 3];
				maximum = std::max(maximum, std::fabs(expected - actual));
			}
		}
	}
	std::cout << std::setprecision(9) << "impulse_response_max=" << maximum << " cases=" << (6 * tree.getLinkCount() + 1)
		<< " limit=" << kTolerance << '\n';
	return maximum <= kTolerance;
}

btConstraintStatus stepForComparison(btPhysXArticulationTgs& tgs, btPhysXArticulation& tree,
	btScalar dt, const btPhysXArticulationTgsInput& input, btAlignedObjectArray<btSpatialMotionVector>* frozen)
{
	if (!frozen) return tgs.step(tree, dt, input);
	btConstraintStatus status = tgs.begin(tree, dt, input);
	if (!status.isOk()) return status;
	while (tgs.getPhase() != btPhysXArticulationTgs::Writeback)
	{
		status = tgs.startIteration();
		if (status.isOk()) status = tgs.endIteration();
		if (!status.isOk()) return status;
	}
	frozen->resize(tree.getLinkCount());
	for (int i = 0; i < tree.getLinkCount(); ++i) (*frozen)[i] = *tgs.getLinkVelocity(i);
	return tgs.finish();
}

bool runTgs(const std::string& scenario)
{
	const bool rotational = scenario.compare(0, 12, "angular_tgs_") == 0;
	const bool fixed = scenario == "tgs_fixed" || scenario == "angular_tgs_fixed";
	const bool rigidTree = scenario == "tgs_rigid_tree";
	btAlignedObjectArray<btPhysXArticulationLinkDesc> definitions = rotational ?
		ArticulationStateFixture::rotationalBranch() : ArticulationStateFixture::freeBranch();
	if (rigidTree) makeFixed(definitions);
	const btPhysXArticulationState initial = rotational ? ArticulationStateFixture::rotationalState(!fixed, 1) :
		ArticulationStateFixture::state(rigidTree ? 0 : 3, !fixed, 1);
	btPhysXArticulation tree;
	CHECK(tree.initialize(904, fixed, definitions, &initial).isOk());
	btPhysXArticulationTgsInput input;
	input.m_gravity.setValue(btScalar(.2), btScalar(-3.7), btScalar(.35));
	input.m_externalForcesEveryPositionIteration = scenario == "tgs_substeps" || scenario == "angular_tgs_substeps";
	input.m_positionIterations = input.m_externalForcesEveryPositionIteration ? 8 : 4;
	input.m_velocityIterations = input.m_externalForcesEveryPositionIteration ? 0 : 2;
	for (int i = 0; i < tree.getDofCount(); ++i) input.m_armature.push_back(btScalar(.19 + i * .12));
	Sdk sdk;
	std::vector<PxArticulationLink*> links;
	CHECK(setupTree(sdk, tree, definitions, links, &input));
	input.m_jointForces.resize(tree.getDofCount(), btScalar(0));
	input.m_linkForces.resize(tree.getLinkCount());
	btPhysXArticulationTgs tgs;
	// PhysX publishes frozen-frame velocities for a fixed base after TGS.
	btAlignedObjectArray<btSpatialMotionVector> stageVelocities;
	btAlignedObjectArray<btSpatialMotionVector>* frozen = rotational && fixed ? &stageVelocities : 0;
	Errors rollout;
	bool firstPassed = true;
	const btScalar dt = btScalar(1.0 / 180.0);
	const int steps = 180;
	for (int frame = 0; frame < steps; ++frame)
	{
		for (int i = 0; i < tree.getDofCount(); ++i)
		{
			input.m_jointForces[i] = btScalar(.4 + .5 * std::sin(frame * .08 + i));
			sdk.m_cache->jointForce[nativeDofIndex(tree, i, links)] = float(input.m_jointForces[i]);
		}
		if (sdk.m_cache) sdk.m_tree->applyCache(*sdk.m_cache, PxArticulationCacheFlag::eFORCE);
		for (int i = 0; i < tree.getLinkCount(); ++i)
		{
			const btScalar variation = btScalar(std::sin(frame * .1 + i));
			btSpatialForceVector& wrench = input.m_linkForces[i];
			wrench.setVector(btVector3(.08, variation * btScalar(.12), -.06), btVector3(variation * btScalar(.5), .09, -.41));
			links[i]->addForce(toPx(wrench.getLinear()), PxForceMode::eFORCE);
			links[i]->addTorque(toPx(wrench.getAngular()), PxForceMode::eFORCE);
		}
		const btConstraintStatus status = stepForComparison(tgs, tree, dt, input, frozen);
		if (!status.isOk()) std::cerr << status.m_message << " link=" << status.m_index << " frame=" << frame << '\n';
		CHECK(status.isOk());
		sdk.m_scene->simulate(float(dt));
		CHECK(sdk.m_scene->fetchResults(true));
		if (frame == 0)
		{
			Errors first;
			CHECK(compare(sdk, tree, links, first, frozen));
			firstPassed = first.report(kTolerance, "one_step ");
		}
		CHECK(compare(sdk, tree, links, rollout, frozen));
	}
	std::cout << "independent_steps=" << steps << '\n';
	return rollout.report(3e-4, "rollout ") && firstPassed;
}

bool runInternal(const std::string& scenario)
{
	const bool limits = scenario == "internal_limits";
	const bool drives = scenario == "internal_drives";
	const bool envelope = scenario == "internal_envelope_substeps";
	const bool substeps = envelope || scenario == "internal_friction_substeps";
	const bool floating = drives || scenario == "internal_friction_substeps";
	btAlignedObjectArray<btPhysXArticulationLinkDesc> definitions;
	definitions.resize(6);
	for (int i = 1; i < definitions.size(); ++i)
	{
		definitions[i].m_parentIndex = 0;
		definitions[i].m_mass = btScalar(2 + i);
		definitions[i].m_inertia.setValue(btScalar(0.5 + i * 0.3), btScalar(0.8 + i * 0.4), btScalar(1.2 + i * 0.2));
		definitions[i].m_parentPose.setOrigin(btVector3(btScalar(.3 * i), btScalar(-.2 * i), btScalar(.05 * i)));
	}
	const btConstraintAxis axes[] = {BT_CONSTRAINT_X, BT_CONSTRAINT_TWIST, BT_CONSTRAINT_SWING2, BT_CONSTRAINT_SWING1};
	const btConstraintArticulationJointType types[] = {BT_CONSTRAINT_ART_PRISMATIC, BT_CONSTRAINT_ART_REVOLUTE,
		BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED, BT_CONSTRAINT_ART_SPHERICAL};
	for (int i = 1; i <= 4; ++i)
	{
		definitions[i].m_jointType = types[i - 1];
		definitions[i].m_motion[axes[i - 1]] = limits ? BT_CONSTRAINT_LIMITED : BT_CONSTRAINT_FREE;
	}
	definitions[4].m_motion[BT_CONSTRAINT_TWIST] = BT_CONSTRAINT_FREE;
	if (drives)
		definitions[4].m_childPose.setRotation(btQuaternion(btVector3(0, 0, 1), btScalar(.3)));
	definitions[5].m_parentIndex = 1;
	btPhysXArticulation tree;
	CHECK(tree.initialize(905, !floating, definitions).isOk());
	btPhysXArticulationState initial = tree.getState();
	for (int i = 1; i <= 4; ++i)
	{
		const btConstraintAxis axis = axes[i - 1];
		const int d = tree.getDofIndex(i, axis);
		const btScalar base = limits && i == 3 ? btScalar(8) : btScalar(0);
		const bool positive = i % 2 != 0;
		const btScalar direction = positive ? btScalar(1) : btScalar(-1);
		initial.m_jointPosition[d] = base + direction * (limits ? btScalar(i == 2 ? .252 : .244) : btScalar(.12));
		initial.m_jointVelocity[d] = direction * (limits ? btScalar(1.2) : btScalar(.32 + i * .15));
		btPhysXArticulationJointParameters parameters;
		parameters.m_frictionCoefficient = !limits && !drives && !envelope ? btScalar(.18) : btScalar(0);
		btPhysXArticulationJointAxisParameters& p = parameters.m_axes[axis];
		p.m_lower = base - btScalar(.25);
		p.m_upper = base + btScalar(.25);
		if (drives || envelope)
		{
			p.m_driveType = positive ? BT_PHYSX_ART_DRIVE_FORCE : BT_PHYSX_ART_DRIVE_ACCELERATION;
			p.m_stiffness = 40 + i * 10;
			p.m_damping = 3 + i;
			p.m_targetPosition = direction * btScalar(.48);
			p.m_targetVelocity = direction * btScalar(.14);
			p.m_maxForce = i == 2 ? btScalar(4) : btScalar(80);
			if (drives && i == 3) p.m_maxVelocity = btScalar(.85);
			if (envelope)
			{
				p.m_envelope.m_maxEffort = btScalar(3.1 + i * 1.3);
				p.m_envelope.m_maxActuatorVelocity = btScalar(.3 + i * .1);
				p.m_envelope.m_speedEffortGradient = btScalar(.02 + i * .014);
				p.m_envelope.m_velocityDependentResistance = btScalar(.2 + i * .1);
			}
			if (i == 4)
			{
				parameters.m_axes[BT_CONSTRAINT_TWIST] = p;
				parameters.m_axes[BT_CONSTRAINT_TWIST].m_targetPosition = btScalar(.34);
			}
		}
		if (!limits && !drives && !envelope && i != 1)
		{
			p.m_staticFrictionEffort = i == 4 ? btScalar(0) : btScalar(1.6 + .4 * i);
			p.m_dynamicFrictionEffort = p.m_staticFrictionEffort * btScalar(.7);
			p.m_viscousFrictionCoefficient = btScalar(.37 + .1 * i);
		}
		CHECK(tree.setJointParameters(i, parameters).isOk());
	}
	CHECK(tree.setState(initial).isOk());
	btPhysXArticulationTgsInput input;
	input.m_positionIterations = limits ? 4 : 8;
	input.m_velocityIterations = 2;
	input.m_externalForcesEveryPositionIteration = substeps;
	input.m_driveLimitsAreForces = drives;
	input.m_lengthScale = btScalar(2);
	input.m_linkCfmScales.resize(tree.getLinkCount(), btScalar(0.02));
	input.m_linkCfmScales[1] = btScalar(0.08);
	if (!limits)
	{
		input.m_armature.resize(tree.getDofCount(), btScalar(.18));
		input.m_gravity.setValue(0, -4, 0);
	}
	Sdk sdk;
	std::vector<PxArticulationLink*> links;
	CHECK(setupTree(sdk, tree, definitions, links, &input));
	input.m_jointForces.resize(tree.getDofCount(), btScalar(0));
	btPhysXArticulationTgs tgs;
	btAlignedObjectArray<btSpatialMotionVector> frozenVelocities;
	Errors rollout;
	const btScalar dt = btScalar(1. / 120);
	const int steps = 90;
	bool firstPassed = false;
	for (int frame = 0; frame < steps; ++frame)
	{
		for (int i = 0; i < tree.getDofCount(); ++i)
		{
			input.m_jointForces[i] = envelope ? btScalar(.45 * std::sin(frame * .1 + i)) : btScalar(0);
			sdk.m_cache->jointForce[nativeDofIndex(tree, i, links)] = float(input.m_jointForces[i]);
		}
		sdk.m_tree->applyCache(*sdk.m_cache, PxArticulationCacheFlag::eFORCE);
		const btConstraintStatus status = stepForComparison(tgs, tree, dt, input, floating ? 0 : &frozenVelocities);
		if (!status.isOk()) std::cerr << status.m_message << " link=" << status.m_index << " frame=" << frame << '\n';
		CHECK(status.isOk());
		sdk.m_scene->simulate(float(dt));
		CHECK(sdk.m_scene->fetchResults(true));
		if (frame == 0)
		{
			Errors first;
			CHECK(compare(sdk, tree, links, first, floating ? 0 : &frozenVelocities));
			firstPassed = first.report(kTolerance, "first_internal_step ");
		}
		CHECK(compare(sdk, tree, links, rollout, floating ? 0 : &frozenVelocities));
		if (!firstPassed && frame < 3)
			for (int d = 0; d < tree.getDofCount(); ++d)
			{
				const PxU32 index = nativeDofIndex(tree, d, links);
				std::cout << "frame=" << frame << " link=" << tree.getDof(d)->m_linkIndex << " axis=" << tree.getDof(d)->m_axis
					<< " q=" << tree.getState().m_jointPosition[d] << '/' << sdk.m_cache->jointPosition[index]
					<< " v=" << tree.getState().m_jointVelocity[d] << '/' << sdk.m_cache->jointVelocity[index] << '\n';
			}
	}
	std::cout << "independent_internal_steps=" << steps << '\n';
	return rollout.report(3e-4, "internal_rollout ") && firstPassed;
}

bool runNativeJointDefaults()
{
	const btAlignedObjectArray<btPhysXArticulationLinkDesc> definitions = ArticulationStateFixture::slider(4);
	const btScalar speeds[] = {1, -1, 140, -140};
	// Make the friction decrement representable at the native float speed cap.
	const btScalar dt = btScalar(1. / 64);
	Errors errors;
	for (const btScalar speed : speeds)
	{
		btPhysXArticulationState initial;
		initial.m_jointPosition.push_back(0);
		initial.m_jointVelocity.push_back(speed);
		btPhysXArticulation tree;
		CHECK(tree.initialize(906, true, definitions, &initial).isOk());
		btPhysXArticulationTgsInput input;
		input.m_velocityIterations = 1;
		input.m_gravity.setValue(0, -20, 0);
		input.m_linkCfmScales.resize(definitions.size(), btScalar(0));
		Sdk sdk;
		std::vector<PxArticulationLink*> links;
		CHECK(setupTree(sdk, tree, definitions, links, &input, true));
		const PxArticulationJointReducedCoordinate& joint = *links[1]->getInboundJoint();
		CHECK(joint.getFrictionCoefficient() == .05f);
		for (int axis = 0; axis < 6; ++axis)
			CHECK(joint.getMaxJointVelocity(nativeAxis(btConstraintAxis(axis))) == 100.f);
		btPhysXArticulationTgs tgs;
		for (int frame = 0; frame < 10; ++frame)
		{
			CHECK(tgs.step(tree, dt, input).isOk());
			sdk.m_scene->simulate(float(dt));
			CHECK(sdk.m_scene->fetchResults(true));
			CHECK(compare(sdk, tree, links, errors));
		}
		const btScalar finalSpeed = tree.getState().m_jointVelocity[0];
		const btScalar expected = btMin(btFabs(speed), btScalar(100)) - 10 * dt *
			(1 + btScalar(input.m_velocityIterations) / input.m_positionIterations);
		CHECK(btFabs(btFabs(finalSpeed) - expected) <= kTolerance && speed * finalSpeed > 0);
		std::cout << "sdk_default_friction=.05 axis_cap=100 initial_speed=" << speed << " speed_after_10_steps=" << finalSpeed << '\n';
	}
	return errors.report(kTolerance, "default_joint_rollout ");
}

bool runCouplings(const std::string& scenario)
{
	const bool combined = scenario == "coupling_combined";
	const bool sameJoint = scenario == "coupling_mimic_same_joint";
	const bool floating = scenario == "coupling_mimic_soft" || scenario == "coupling_spatial_tendon" || combined;
	btAlignedObjectArray<btPhysXArticulationLinkDesc> definitions;
	definitions.resize(6);
	const int parents[] = {-1, 0, 1, 1, 2, 3};
	const btConstraintArticulationJointType types[] = {BT_CONSTRAINT_ART_FIXED, BT_CONSTRAINT_ART_PRISMATIC,
		BT_CONSTRAINT_ART_REVOLUTE, BT_CONSTRAINT_ART_PRISMATIC, BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED, BT_CONSTRAINT_ART_SPHERICAL};
	const btConstraintAxis axes[] = {BT_CONSTRAINT_X, BT_CONSTRAINT_X, BT_CONSTRAINT_TWIST, BT_CONSTRAINT_Z,
		BT_CONSTRAINT_SWING2, BT_CONSTRAINT_TWIST};
	for (int i = 0; i < definitions.size(); ++i)
	{
		btPhysXArticulationLinkDesc& link = definitions[i];
		link.m_parentIndex = parents[i];
		link.m_jointType = types[i];
		link.m_mass = btScalar(1.7 + i * .4);
		link.m_inertia.setValue(btScalar(.6 + i * .14), btScalar(.9 + i * .17), btScalar(.75 + i * .11));
		link.m_comLocalPose = ArticulationStateFixture::pose(btVector3(0, 1, 1), btScalar(.05 * i), btVector3(.035, -.025, .012));
		if (!i) continue;
		link.m_motion[axes[i]] = combined && i == 2 ? BT_CONSTRAINT_LIMITED : BT_CONSTRAINT_FREE;
		link.m_parentPose = ArticulationStateFixture::pose(btVector3(1, 2, -1), btScalar(.19 * i), btVector3(.2 + .035 * i, -.12, .06 * i));
		link.m_childPose = ArticulationStateFixture::pose(btVector3(1, -2, 1), btScalar(-.07 * i), btVector3(-.08, .035, -.03));
	}
	definitions[5].m_motion[BT_CONSTRAINT_SWING1] = BT_CONSTRAINT_FREE;
	btPhysXArticulation tree;
	CHECK(tree.initialize(906, !floating, definitions).isOk());
	btPhysXArticulationState initial = tree.getState();
	const btScalar positions[] = {btScalar(.11), btScalar(-.04), btScalar(.045), btScalar(.07), btScalar(.02), btScalar(-.03)};
	for (int i = 0; i < tree.getDofCount(); ++i)
	{
		initial.m_jointPosition[i] = positions[i];
		initial.m_jointVelocity[i] = btScalar(.04 * (i - 2));
	}
	if (floating)
	{
		initial.m_rootAngularVelocity.setValue(btScalar(.12), btScalar(-.08), btScalar(.06));
		initial.m_rootLinearVelocity.setValue(btScalar(.05), btScalar(.03), btScalar(-.07));
	}
	CHECK(tree.setState(initial).isOk());
	btPhysXArticulationCouplings couplings;
	if (scenario == "coupling_mimic_hard" || scenario == "coupling_mimic_soft" || combined)
	{
		btPhysXArticulationMimicJoint& joint = couplings.m_mimicJoints.expand();
		joint.m_a = btPhysXArticulationAxisRef(2, axes[2]);
		joint.m_b = btPhysXArticulationAxisRef(3, axes[3]);
		joint.m_ratio = btScalar(-.5);
		joint.m_offset = btScalar(.061);
		if (floating)
		{
			joint.m_naturalFrequency = 15;
			joint.m_dampingRatio = btScalar(1.2);
		}
		btPhysXArticulationMimicJoint& serial = couplings.m_mimicJoints.expand();
		serial.m_a = btPhysXArticulationAxisRef(1, axes[1]);
		serial.m_b = btPhysXArticulationAxisRef(4, axes[4]);
		serial.m_ratio = btScalar(.4);
		serial.m_offset = btScalar(-.136);
		if (floating)
		{
			serial.m_naturalFrequency = 22;
			serial.m_dampingRatio = btScalar(.9);
		}
	}
	if (sameJoint)
	{
		btPhysXArticulationMimicJoint& joint = couplings.m_mimicJoints.expand();
		joint.m_a = btPhysXArticulationAxisRef(5, BT_CONSTRAINT_TWIST);
		joint.m_b = btPhysXArticulationAxisRef(5, BT_CONSTRAINT_SWING1);
		joint.m_ratio = btScalar(-.6);
		joint.m_offset = btScalar(-.035);
	}
	if (scenario == "coupling_fixed_tendon" || combined)
	{
		couplings.m_fixedTendons.emplace_back();
		btPhysXArticulationFixedTendon& tendon = couplings.m_fixedTendons.back();
		tendon.m_spring.m_stiffness = 34;
		tendon.m_spring.m_damping = btScalar(1.7);
		tendon.m_spring.m_offset = btScalar(.19);
		tendon.m_spring.m_limitStiffness = 61;
		tendon.m_length.m_restLength = btScalar(.105);
		tendon.m_length.m_lower = btScalar(.04);
		tendon.m_length.m_upper = btScalar(.125);
		tendon.m_joints.resize(4);
		const int nodes[] = {1, 2, 3, 4};
		const int parent[] = {-1, 0, 0, 1};
		const btScalar measurement[] = {4, 1, 0, btScalar(-.28)};
		const btScalar effort[] = {3, btScalar(1.6), btScalar(-.8), combined ? btScalar(0) : btScalar(.54)};
		for (int i = 0; i < 4; ++i)
		{
			btPhysXArticulationTendonJoint& node = tendon.m_joints[i];
			node.m_parent = parent[i];
			node.m_joint = btPhysXArticulationAxisRef(nodes[i], axes[nodes[i]]);
			node.m_coefficient = measurement[i];
			node.m_recipCoefficient = effort[i];
		}
	}
	if (scenario == "coupling_spatial_tendon" || combined)
	{
		couplings.m_spatialTendons.emplace_back();
		btPhysXArticulationSpatialTendon& tendon = couplings.m_spatialTendons.back();
		tendon.m_spring.m_stiffness = 27;
		tendon.m_spring.m_damping = btScalar(.85);
		tendon.m_spring.m_offset = btScalar(-.03);
		tendon.m_spring.m_limitStiffness = 36;
		tendon.m_attachments.resize(5);
		const int nodes[] = {1, 3, 4, 2, 5};
		const int parent[] = {-1, 0, 1, 0, 1};
		const btScalar coefficients[] = {btScalar(0.7), btScalar(.9), btScalar(1.2), btScalar(1.05), btScalar(.48)};
		for (int i = 0; i < 5; ++i)
		{
			btPhysXArticulationAttachment& point = tendon.m_attachments[i];
			point.m_parent = parent[i];
			point.m_link = nodes[i];
			point.m_coefficient = coefficients[i];
			point.m_offset.setValue(btScalar(-.05 + i * .017), btScalar(.06 - i * .011), btScalar(-.025 + i * .018));
			if ((i & 1) != 0) point.m_offsetFrame = BT_CONSTRAINT_COM_FRAME;
			if (i < 2) continue;
			point.m_length.m_restLength = btScalar(.24 + i * .017);
			point.m_length.m_lower = btScalar(.19 + i * .014);
			point.m_length.m_upper = btScalar(.29 + i * .02);
		}
	}
	CHECK(tree.setCouplings(couplings).isOk());
	if (combined)
	{
		btPhysXArticulationJointParameters parameters;
		parameters.m_frictionCoefficient = 0;
		btPhysXArticulationJointAxisParameters& drive = parameters.m_axes[BT_CONSTRAINT_TWIST];
		drive.m_lower = btScalar(-.25);
		drive.m_upper = btScalar(.25);
		drive.m_driveType = BT_PHYSX_ART_DRIVE_FORCE;
		drive.m_targetPosition = btScalar(.11);
		drive.m_stiffness = 18;
		drive.m_damping = 3;
		drive.m_maxForce = 20;
		drive.m_staticFrictionEffort = btScalar(.18);
		drive.m_dynamicFrictionEffort = btScalar(.12);
		CHECK(tree.setJointParameters(2, parameters).isOk());
	}
	btPhysXArticulationTgsInput input;
	input.m_positionIterations = 8;
	input.m_velocityIterations = 2;
	input.m_externalForcesEveryPositionIteration = combined;
	input.m_driveLimitsAreForces = true;
	if (combined)
	{
		input.m_gravity.setValue(btScalar(.12), btScalar(-1.7), btScalar(.08));
		input.m_jointForces.resize(tree.getDofCount(), btScalar(0));
		input.m_linkForces.resize(tree.getLinkCount());
	}
	for (int i = 0; i < tree.getDofCount(); ++i) input.m_armature.push_back(btScalar(.06 + i * .014));
	Sdk sdk;
	std::vector<PxArticulationLink*> links;
	CHECK(setupTree(sdk, tree, definitions, links, &input));
	PxArticulationAttachment* movingPoint = 0;
	if (!couplings.m_spatialTendons.empty())
	{
		PxArticulationSpatialTendon* spatial = 0;
		CHECK(sdk.m_tree->getSpatialTendons(&spatial, 1) == 1 && spatial);
		CHECK(spatial->getAttachments(&movingPoint, 1, 1) == 1 && movingPoint);
	}
	btPhysXArticulationTgs tgs;
	btAlignedObjectArray<btSpatialMotionVector> frozenVelocities;
	btAlignedObjectArray<btSpatialMotionVector>* frozen = floating ? 0 : &frozenVelocities;
	Errors rollout;
	const btScalar dt = btScalar(1. / 120);
	const int steps = 100;
	bool firstPassed = false;
	for (int frame = 0; frame < steps; ++frame)
	{
		if (movingPoint && frame == 25)
		{
			btPhysXArticulationAttachment& point = couplings.m_spatialTendons[0].m_attachments[1];
			point.m_offset += btVector3(btScalar(.023), btScalar(-.015), btScalar(.012));
			movingPoint->setRelativeOffset(toPx(point.m_offset));
			CHECK(tree.setCouplings(couplings).isOk());
		}
		if (combined)
		{
			for (int d = 0; d < tree.getDofCount(); ++d)
			{
				input.m_jointForces[d] = btScalar(.07 * std::sin(frame * .09 + d));
				sdk.m_cache->jointForce[nativeDofIndex(tree, d, links)] = float(input.m_jointForces[d]);
			}
			sdk.m_tree->applyCache(*sdk.m_cache, PxArticulationCacheFlag::eFORCE);
			input.m_linkForces[4].setLinear(btVector3(btScalar(.12), btScalar(-.07), btScalar(.03)));
			links[4]->addForce(toPx(input.m_linkForces[4].getLinear()), PxForceMode::eFORCE);
		}
		const btConstraintStatus status = stepForComparison(tgs, tree, dt, input, frozen);
		if (!status.isOk()) std::cerr << status.m_message << " index=" << status.m_index << " frame=" << frame << '\n';
		CHECK(status.isOk());
		sdk.m_scene->simulate(float(dt));
		CHECK(sdk.m_scene->fetchResults(true));
		if (frame == 0)
		{
			Errors first;
			CHECK(compare(sdk, tree, links, first, frozen));
			firstPassed = first.report(kTolerance, "first_coupled_step ");
		}
		CHECK(compare(sdk, tree, links, rollout, frozen));
		if (!firstPassed && frame < 2)
			for (int d = 0; d < tree.getDofCount(); ++d)
			{
				const PxU32 index = nativeDofIndex(tree, d, links);
				std::cout << "frame=" << frame << " link=" << tree.getDof(d)->m_linkIndex << " axis=" << tree.getDof(d)->m_axis
					<< " q=" << tree.getState().m_jointPosition[d] << '/' << sdk.m_cache->jointPosition[index]
					<< " v=" << tree.getState().m_jointVelocity[d] << '/' << sdk.m_cache->jointVelocity[index] << '\n';
			}
	}
	std::cout << "independent_coupled_steps=" << steps << '\n';
	return rollout.report(3e-4, "coupled_rollout ") && firstPassed;
}
}

int main(int argc, char** argv)
{
	if (argc != 2) return 2;
	const std::string scenario = argv[1];
	if (scenario == "response_fixed" || scenario == "response_floating") return runResponse(scenario == "response_fixed") ? 0 : 1;
	if (scenario == "angular_response_fixed" || scenario == "angular_response_floating")
		return runResponse(scenario == "angular_response_fixed", true) ? 0 : 1;
	if (scenario == "tgs_fixed" || scenario == "tgs_floating" || scenario == "tgs_substeps" || scenario == "tgs_rigid_tree")
		return runTgs(scenario) ? 0 : 1;
	if (scenario == "angular_tgs_fixed" || scenario == "angular_tgs_floating" || scenario == "angular_tgs_substeps")
		return runTgs(scenario) ? 0 : 1;
	if (scenario == "internal_limits" || scenario == "internal_drives" || scenario == "internal_envelope_substeps" ||
		scenario == "internal_friction_full" || scenario == "internal_friction_substeps")
		return runInternal(scenario) ? 0 : 1;
	if (scenario == "internal_native_defaults") return runNativeJointDefaults() ? 0 : 1;
	if (scenario.compare(0, 9, "coupling_") == 0) return runCouplings(scenario) ? 0 : 1;
	if (scenario != "root" && scenario != "fixed_links" && scenario != "fixed" && scenario != "floating" &&
		scenario != "fixed_state_write" && scenario != "angular_state_fixed" && scenario != "angular_state_floating") return 2;
	return run(scenario) ? 0 : 1;
}
