#include "BulletDynamics/Featherstone/btPhysXArticulationDynamics.h"
#include "articulation_state_fixture.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationTgs.h"
#include "PxPhysicsAPI.h"
#ifdef BT_TEST_PHYSX_THREE_PATH
#include "three_path_fixture.h"
#endif
#include "articulation_hybrid_fixture.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"
#include "BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXJointGeometry.h"
#include "BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h"
#include "BulletDynamics/ConstraintSolver/btDistanceConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXSphericalConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h"
#include <memory>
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

struct SceneOverrides
{
	PxSimulationFilterShader filter=PxDefaultSimulationFilterShader;
	PxSimulationEventCallback* events=nullptr;
	bool pcm=true, contactLast=false;
	int ccdPasses=0;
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
	bool initialize(bool fixedBase, const btPhysXArticulationTgsInput* input, bool residuals = false, bool stabilization = false,
		const SceneOverrides* overrides = nullptr)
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
		if (overrides)
		{
			descriptor.filterShader=overrides->filter;
			descriptor.simulationEventCallback=overrides->events;
			if (overrides->ccdPasses)
			{
				descriptor.flags|=PxSceneFlag::eENABLE_CCD;
				descriptor.ccdMaxPasses=PxU32(overrides->ccdPasses);
			}
			if (!overrides->pcm) descriptor.flags.clear(PxSceneFlag::eENABLE_PCM);
			if (overrides->contactLast) descriptor.flags|=PxSceneFlag::eSOLVE_ARTICULATION_CONTACT_LAST;
		}
		descriptor.solverType = PxSolverType::eTGS;
		if (stabilization) descriptor.flags |= PxSceneFlag::eENABLE_STABILIZATION;
		if (residuals) descriptor.flags |= PxSceneFlag::eENABLE_SOLVER_RESIDUAL_REPORTING;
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

bool populateLinks(PxArticulationReducedCoordinate& owner, const btPhysXArticulation& tree,
	const btAlignedObjectArray<btPhysXArticulationLinkDesc>& definitions, std::vector<PxArticulationLink*>& links,
	const btPhysXArticulationTgsInput* input, bool useSdkJointDefaults)
{
	const auto& state=tree.getState();
	for (int i = 0; i < definitions.size(); ++i)
	{
		const btPhysXArticulationLinkDesc& desc = definitions[i];
		const PxTransform pose = i == 0 ? toPx(state.m_rootPose) : PxTransform(PxVec3(-4, 8, 9));
		PxArticulationLink* link = owner.createLink(i == 0 ? 0 : links[desc.m_parentIndex], pose);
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
	return true;
}

bool setupTree(Sdk& sdk, const btPhysXArticulation& tree, const btAlignedObjectArray<btPhysXArticulationLinkDesc>& definitions,
	std::vector<PxArticulationLink*>& links, const btPhysXArticulationTgsInput* input = 0, bool useSdkJointDefaults = false,
	bool residuals = false, const SceneOverrides* overrides = nullptr)
{
	const btPhysXArticulationState& state = tree.getState();
	CHECK(sdk.initialize(tree.hasFixedBase(), input, residuals, false, overrides));
	CHECK(populateLinks(*sdk.m_tree,tree,definitions,links,input,useSdkJointDefaults));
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
bool runUnified(const std::string& mode)
{
	using namespace ArticulationHybridFixture;
	const bool gear = mode == "unified_gear", rack = mode == "unified_rack";
	const bool rigid = mode == "unified_rigid", cross = mode == "unified_cross";
	const bool world = !rigid && !cross && !gear && !rack && mode != "unified_same";
	auto defs = ArticulationStateFixture::slider(2);
	if (!rigid && !world && !cross)
	{
		defs.resize(3);
		defs[2] = defs[1];
	}
	if (gear || rack)
		for (int i=1; i<=(gear?2:1); ++i)
		{
			defs[i].m_jointType = i==1 ? BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED : BT_CONSTRAINT_ART_REVOLUTE;
			defs[i].m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_LOCKED;
			defs[i].m_motion[BT_CONSTRAINT_TWIST] = BT_CONSTRAINT_FREE;
		}
	btPhysXArticulation tree, other;
	CHECK(tree.initialize(101,true,defs).isOk());
	auto initial=tree.getState();
	initial.m_jointVelocity[0]=3;
	CHECK(tree.setState(initial).isOk());
	btPhysXArticulationTgsInput input;
	Sdk sdk;
	std::vector<PxArticulationLink*> links;
	CHECK(setupTree(sdk,tree,defs,links,&input));
	btSphereShape shape(btScalar(.1));
	btRigidBody body(2,0,&shape,btVector3(1,1,1));
	Scene scene;
	auto& w=scene.m_world;
	CHECK(w.addArticulation(tree,input).isOk());
	PxRigidDynamic* pxBody=0;
	if (rigid)
	{
		pxBody=sdk.m_physics->createRigidDynamic(PxTransform(PxIdentity));
		CHECK(pxBody);
		pxBody->setMass(2);
		pxBody->setMassSpaceInertiaTensor(PxVec3(1));
		pxBody->setLinearDamping(0);
		pxBody->setAngularDamping(0);
		pxBody->setSleepThreshold(0);
		sdk.m_scene->addActor(*pxBody);
		w.addRigidBody(&body);
	}
	PxArticulationReducedCoordinate* secondTree = 0;
	PxArticulationLink* otherLink = 0;
	if (cross)
	{
		CHECK(other.initialize(102,true,defs).isOk() && w.addArticulation(other,input).isOk());
		secondTree=sdk.m_physics->createArticulationReducedCoordinate();
		CHECK(secondTree);
		secondTree->setArticulationFlag(PxArticulationFlag::eFIX_BASE,true);
		secondTree->setSleepThreshold(0);
		secondTree->setSolverIterationCounts(4,1);
		PxArticulationLink* root=secondTree->createLink(0,PxTransform(PxIdentity));
		otherLink=secondTree->createLink(root,PxTransform(PxIdentity));
		CHECK(root && otherLink);
		otherLink->setMass(2);
		otherLink->setMassSpaceInertiaTensor(PxVec3(1));
		otherLink->setLinearDamping(0);
		otherLink->setAngularDamping(0);
		auto* slider=otherLink->getInboundJoint();
		slider->setJointType(PxArticulationJointType::ePRISMATIC);
		slider->setMotion(PxArticulationAxis::eX,PxArticulationMotion::eFREE);
		CHECK(sdk.m_scene->addArticulation(*secondTree));
	}
	const btTransform identity=btTransform::getIdentity();
	PxTransform id(PxIdentity);
	btRigidBody& a=*w.getArticulationJointEndpoint(tree,1);
	btRigidBody& b=world ? btTypedConstraint::getFixedBody() : rigid ? body : cross ? *w.getArticulationJointEndpoint(other,1) : *w.getArticulationJointEndpoint(tree,2);
	std::unique_ptr<btTypedConstraint> joint;
	PxJoint* pxJoint=0;
	if (gear || rack)
	{
		btPhysXCouplingConstraint* coupling;
		if (gear)
		{
			coupling=new btPhysXGearConstraint(a,b,identity,identity);
			auto* native=PxGearJointCreate(*sdk.m_physics,links[1],id,links[2],id);
			CHECK(native && native->setHinges(links[1]->getInboundJoint(),links[2]->getInboundJoint()));
			native->setGearRatio(-1.25f);
			pxJoint=native;
		}
		else
		{
			coupling=new btPhysXRackAndPinionConstraint(a,b,identity,identity);
			auto* native=PxRackAndPinionJointCreate(*sdk.m_physics,links[1],id,links[2],id);
			CHECK(native && native->setJoints(links[1]->getInboundJoint(),links[2]->getInboundJoint()));
			native->setRatio(-1.25f);
			pxJoint=native;
		}
		joint.reset(coupling);
		CHECK(w.bindCoupling(*coupling,btPhysXCouplingCoordinate(101,1),btPhysXCouplingCoordinate(101,2)).isOk());
		CHECK(coupling->setRatio(btScalar(-1.25)).isOk());
	}
	else if (mode=="unified_distance" || mode=="unified_spring")
	{
		PxDistanceJoint* d=PxDistanceJointCreate(*sdk.m_physics,links[1],PxTransform(PxVec3(.05f,0,0)),0,id);
		CHECK(d);
		d->setTolerance(.025f);
		d->setMaxDistance(0);
		d->setDistanceJointFlag(PxDistanceJointFlag::eMAX_DISTANCE_ENABLED,true);
		pxJoint=d;
		auto* row=new btDistanceConstraint(a,btVector3(.05,0,0),kZero);
		joint.reset(row);
		if (mode=="unified_spring")
		{
			btDistanceConstraintParameters params;
			params.m_flags |= BT_DISTANCE_SPRING_ENABLED;
			params.m_stiffness=30; params.m_damping=2;
			CHECK(row->setParameters(params).isOk());
			d->setDistanceJointFlag(PxDistanceJointFlag::eSPRING_ENABLED,true);
			d->setStiffness(30); d->setDamping(2);
		}
	}
	else if (mode=="unified_revolute")
	{
		pxJoint=PxRevoluteJointCreate(*sdk.m_physics,links[1],id,0,id);
		joint.reset(new btPhysXRevoluteConstraint(a,identity,identity));
	}
	else if (mode=="unified_prismatic")
	{
		const btTransform frame(btQuaternion(btVector3(0,0,1),SIMD_HALF_PI));
		pxJoint=PxPrismaticJointCreate(*sdk.m_physics,links[1],toPx(frame),0,toPx(frame));
		joint.reset(new btPhysXPrismaticConstraint(a,frame,frame));
	}
	else if (mode=="unified_spherical")
	{
		pxJoint=PxSphericalJointCreate(*sdk.m_physics,links[1],id,0,id);
		joint.reset(new btPhysXSphericalConstraint(a,identity,identity));
	}
	else if (mode=="unified_d6")
	{
		pxJoint=PxD6JointCreate(*sdk.m_physics,links[1],id,0,id);
		joint.reset(new btPhysXD6Constraint(a,identity,identity));
	}
	else
	{
		PxRigidActor* pxB = world ? 0 : rigid ? static_cast<PxRigidActor*>(pxBody) : cross ? otherLink : links[2];
		pxJoint=PxFixedJointCreate(*sdk.m_physics,links[1],id,pxB,id);
		joint.reset(world ? new btPhysXFixedConstraint(a,identity,identity) : new btPhysXFixedConstraint(a,b,identity,identity));
	}
	CHECK(pxJoint && w.addTgsConstraint(*joint).isOk());
	Errors result;
	double impulseError=0;
	for (int k=0;k<20;++k)
	{
		CHECK(scene.step());
		sdk.m_scene->simulate(float(kDt));
		CHECK(sdk.m_scene->fetchResults(true));
		CHECK(compare(sdk,tree,links,result));
		if (rigid)
		{
			result.pose(body.getCenterOfMassTransform(),pxBody->getGlobalPose());
			result.linear=std::max(result.linear,error(body.getLinearVelocity(),pxBody->getLinearVelocity()));
		}
		if (cross)
		{
			result.pose(other.getLinkState(1)->m_actorWorld,otherLink->getGlobalPose());
			result.linear=std::max(result.linear,error(other.getLinkState(1)->m_linearVelocity,otherLink->getLinearVelocity()));
		}
		PxVec3 force,torque;
		pxJoint->getConstraint()->getForce(force,torque);
		const auto& feedback=joint->getPhysXTgsFeedback();
		impulseError=std::max(impulseError,error(feedback.m_linearImpulse,force*float(kDt)));
		impulseError=std::max(impulseError,error(feedback.m_angularImpulse,torque*float(kDt)));
		if (k==0) result.report(kTolerance,"first ");
	}
	w.removeConstraint(joint.get());
	pxJoint->release();
	if (cross) secondTree->release();
	if (rigid) { pxBody->release(); w.removeRigidBody(&body); }
	std::cout<<mode<<" frames=20 impulse_error="<<impulseError<<'\n';
	return result.report(kTolerance,"rollout ") && impulseError<kTolerance;
}
struct RawData
{
	float scale, target;
	unsigned flags;
	float limit;
	bool pulley;
};

PxU32 nativePrep(Px1DConstraint* rows, PxVec3p& offset, PxU32 capacity, PxConstraintInvMassScale& mass,
	const void* block, const PxTransform& a, const PxTransform& b, bool, PxVec3p& anchorA, PxVec3p& anchorB)
{
	if (capacity < 1) return 0;
	const RawData& data = *static_cast<const RawData*>(block);
	anchorA = a.p;
	anchorB = b.p;
	offset = PxVec3(0);
	mass.linear1 = data.scale;
	Px1DConstraint& row = rows[0];
	row.linear0 = row.linear1 = PxVec3(1,0,0);
	row.angular0 = row.angular1 = PxVec3(0);
	row.geometricError = 0;
	row.velocityTarget = data.target;
	row.minImpulse = -data.limit;
	row.maxImpulse = data.limit;
	row.flags = PxU16(data.flags);
	row.solveHint = PxConstraintSolveHint::eNONE;
	// Two fixed anchors, body attachments at COM. Equal initial lengths
	// and ratio two exercise opposite B signs and asymmetric Jacobians.
	if (data.pulley)
	{
		offset = b.p-a.p;
		PxVec3 d0 = PxVec3(2,0,0)-a.p;
		PxVec3 d1 = PxVec3(2,0,0)-b.p;
		row.geometricError = 3.9f - (d0.normalize()+d1.normalize());
		row.linear0 = d0;
		row.linear1 = -2.f*d1;
		if (row.geometricError < 0) row.minImpulse = 0;
		else if (row.geometricError > 0) row.maxImpulse = 0;
	}
	if (data.flags & Px1DConstraintFlag::eANGULAR_CONSTRAINT)
	{
		row.linear0 = row.linear1 = PxVec3(0);
		row.angular0 = row.angular1 = PxVec3(1,0,0);
		mass.angular1 = 3;
	}
	if (data.flags & Px1DConstraintFlag::eSPRING)
	{
		row.mods.spring.stiffness = 120;
		row.mods.spring.damping = 8;
	}
	if (data.flags & Px1DConstraintFlag::eRESTITUTION)
	{
		row.mods.bounce.restitution = .5f;
		row.mods.bounce.velocityThreshold = .1f;
	}
	return 1;
}

struct RawNative : PxConstraintConnector
{
	RawData data;
	int released = 0;
	void* prepareData() override { return &data; }
	bool updatePvdProperties(physx::pvdsdk::PvdDataStream&,const PxConstraint*,PxPvdUpdateType::Enum) const override { return false; }
	void updateOmniPvdProperties() const override {}
	void onConstraintRelease() override { ++released; }
	void onComShift(PxU32) override {}
	void onOriginShift(const PxVec3&) override {}
	void* getExternalReference(PxU32& type) override { type = 71; return this; }
	PxBase* getSerializable() override { return 0; }
	PxConstraintSolverPrep getPrep() const override { return nativePrep; }
	const void* getConstantBlock() const override { return &data; }
};

struct RawPort : btPhysXConstraintConnector
{
	RawData data;
	int released = 0;
	const void* prepareData(unsigned& size) override { size = sizeof(data); return &data; }
	void onConstraintRelease() override { ++released; }
};

unsigned portPrep(btPhysX1DConstraint* rows, btVector3& offset, unsigned capacity, btPhysXConstraintInvMassScale& mass,
	const void* block, const btTransform& a, const btTransform& b, bool, btVector3& anchorA, btVector3& anchorB)
{
	if (capacity < 1) return 0;
	const RawData& data = *static_cast<const RawData*>(block);
	anchorA = a.getOrigin();
	anchorB = b.getOrigin();
	offset.setZero();
	mass.linear1 = data.scale;
	btPhysX1DConstraint& row = rows[0];
	row.linear0 = row.linear1 = btVector3(1,0,0);
	row.velocityTarget = data.target;
	row.minImpulse = -data.limit;
	row.maxImpulse = data.limit;
	row.flags = data.flags;
	if (data.flags & BT_PX_1D_ANGULAR)
	{
		row.linear0 = row.linear1 = btVector3(0,0,0);
		row.angular0 = row.angular1 = btVector3(1,0,0);
		mass.angular1 = 3;
	}
	if (data.pulley)
	{
		offset = b.getOrigin()-a.getOrigin();
		const btVector3 top(2,0,0);
		const btVector3 d0 = top-a.getOrigin(), d1 = top-b.getOrigin();
		row.geometricError = btScalar(3.9f)-(d0.length()+d1.length());
		row.linear0 = d0.normalized();
		row.linear1 = -2*d1.normalized();
		if (row.geometricError < 0) row.minImpulse = 0;
		else if (row.geometricError > 0) row.maxImpulse = 0;
	}
	row.stiffness = 120;
	row.damping = 8;
	row.restitution = btScalar(.5);
	row.velocityThreshold = btScalar(.1);
	return 1;
}

bool runRaw(const std::string& mode)
{
	RawNative source;
	RawPort port;
	Sdk sdk;
	const bool residuals = mode == "raw_residual";
	CHECK(sdk.initialize(true,0,residuals));
	const bool drive = mode == "raw_drive";
	const bool bounce = mode == "raw_bounce";
	const bool broken = mode == "raw_break";
	RawData data = {mode == "raw_scale" ? 3.f : 1.f,0.f,Px1DConstraintFlag::eOUTPUT_FORCE,drive ? 6.f : 1.e6f,mode == "raw_pulley"};
	if (mode == "raw_angular") data.flags |= Px1DConstraintFlag::eANGULAR_CONSTRAINT;
	if (drive) data.flags |= Px1DConstraintFlag::eHAS_DRIVE_LIMIT;
	if (bounce) data.flags |= Px1DConstraintFlag::eRESTITUTION;
	if (mode == "raw_spring" || mode == "raw_accel") data.flags |= Px1DConstraintFlag::eSPRING;
	if (mode == "raw_accel") data.flags |= Px1DConstraintFlag::eACCELERATION_SPRING;
	if (mode == "raw_silent") data.flags = 0;
	if (residuals) data.flags = Px1DConstraintFlag::eSPRING;
	port.data = source.data = data;
	const float dt = 1.f/60.f;
	btSphereShape shape(btScalar(.1));
	btRigidBody a(1,0,&shape,btVector3(1,1,1)), b(1,0,&shape,btVector3(1,1,1));
	ArticulationHybridFixture::Scene scene;
	auto& world = scene.m_world;
	world.addRigidBody(&a,1,0);
	world.addRigidBody(&b,1,0);
	PxRigidDynamic* pa = sdk.m_physics->createRigidDynamic(PxTransform(PxIdentity));
	PxRigidDynamic* pb = sdk.m_physics->createRigidDynamic(PxTransform(PxIdentity));
	for (auto* body : {pa,pb})
	{
		body->setMass(1);
		body->setMassSpaceInertiaTensor(PxVec3(1));
		body->setLinearDamping(0);
		body->setAngularDamping(0);
		body->setSleepThreshold(0);
		body->setSolverIterationCounts(4,1);
		sdk.m_scene->addActor(*body);
	}
	const PxVec3 v(bounce ? -2.f : 2.f,0,0);
	if (mode == "raw_angular")
	{
		pa->setAngularVelocity(v);
		a.setAngularVelocity(btVector3(v.x,0,0));
	}
	else
	{
		pa->setLinearVelocity(v);
		a.setLinearVelocity(btVector3(v.x,0,0));
	}
	PxConstraintShaderTable nativeTable = {nativePrep,0,drive ? PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES : PxConstraintFlag::Enum(0)};
	PxConstraint* raw = sdk.m_physics->createConstraint(pa,pb,source,nativeTable,sizeof(data));
	CHECK(raw);
	btPhysXConstraintShaderTable portTable = {portPrep,0,unsigned(nativeTable.flag)};
	btPhysXCustomConstraint* joint;
	CHECK(world.getConstraintLifecycle().createConstraint(81,&a,&b,port,portTable,sizeof(data),BT_CONSTRAINT_BACKEND_PHYSX_TGS,joint).isOk());
	CHECK(world.getConstraintLifecycle().setSolverResidualReporting(residuals).isOk());
	double maxResidualError = 0, maxResidual = 0;
	if (mode == "raw_threshold")
	{
		raw->setMinResponseThreshold(3);
		CHECK(joint->setMinResponseThreshold(3).isOk());
	}
	if (broken) { raw->setBreakForce(1,1); CHECK(joint->setBreakForce(1,1).isOk()); }
	double maxError = 0;
	const int frames = broken ? 1 : 12;
	for (int i = 0; i < frames; ++i)
	{
		if (mode == "raw_dirty" && i == 3)
		{
			port.data.target = source.data.target = .75f;
			raw->markDirty();
			CHECK(joint->markDirty().isOk());
		}
		if (mode == "raw_rebind" && i == 3)
		{
			raw->setActors(pa,0);
			CHECK(joint->setActors(&a,0).isOk());
		}
		sdk.m_scene->simulate(dt);
		CHECK(sdk.m_scene->fetchResults(true) && world.stepSimulation(dt,0)==1 && world.getArticulationStatus().isOk());
		PxVec3 force, torque;
		raw->getForce(force,torque);
		btVector3 linear, angular;
		joint->getForce(linear,angular);
		const double errors[] = {a.getCenterOfMassPosition().x()-pa->getGlobalPose().p.x,
			b.getCenterOfMassPosition().x()-pb->getGlobalPose().p.x,
			a.getLinearVelocity().x()-pa->getLinearVelocity().x, b.getLinearVelocity().x()-pb->getLinearVelocity().x,
			a.getAngularVelocity().x()-pa->getAngularVelocity().x, b.getAngularVelocity().x()-pb->getAngularVelocity().x,
			(linear.x()-force.x)*dt, (angular.x()-torque.x)*dt};
		for (double error : errors) { CHECK(std::isfinite(error)); maxError = std::max(maxError,std::abs(error)); }
		if (residuals)
		{
			const auto src = raw->getSolverResidual();
			const auto dst = joint->getSolverResidual();
			maxResidual = std::max(maxResidual,double(src.positionIterationResidual));
			maxResidualError = std::max(maxResidualError,std::abs(double(src.positionIterationResidual-dst.positionIterationResidual)));
			maxResidualError = std::max(maxResidualError,std::abs(double(src.velocityIterationResidual-dst.velocityIterationResidual)));
		}
		CHECK(raw->getFlags().isSet(PxConstraintFlag::eBROKEN)==joint->isBroken() && joint->isBroken()==broken);
	}
	raw->release();
	CHECK(joint->release().isOk());
	pa->release(); pb->release();
	world.removeRigidBody(&a); world.removeRigidBody(&b);
	CHECK(source.released==1 && port.released==1);
	std::cout << mode << " frames=" << frames << " max_abs_pose_velocity_impulse=" << maxError << '\n';
	if (residuals)
	{
		std::cout << "max_native_residual=" << maxResidual << " max_residual_error=" << maxResidualError << '\n';
		CHECK(maxResidual > 0 && maxResidualError < kTolerance);
	}
	return maxError < kTolerance;
}

bool kinematicOracle()
{
	Sdk sdk;
	CHECK(sdk.initialize(true,0));
	PxRigidDynamic* actor = sdk.m_physics->createRigidDynamic(PxTransform(PxIdentity));
	CHECK(actor);
	actor->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC,true);
	sdk.m_scene->addActor(*actor);
	btSphereShape shape(btScalar(.1));
	btRigidBody body(0,0,&shape,btVector3(0,0,0));
	body.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
	ArticulationHybridFixture::Scene scene;
	auto& w = scene.m_world;
	w.addRigidBody(&body,1,0);
	const float dt = .01f;
	double maximum = 0;
	bool match = true;
	for (int i = 0; i < 9; ++i)
	{
		if (i==0 || i==1 || i==6)
		{
			btTransform target(btQuaternion(btVector3(0,0,1),btScalar(.1)*(i+1)),btVector3(btScalar(.01)*(i+1),0,0));
			actor->setKinematicTarget(toPx(target));
			CHECK(body.setPhysXKinematicTarget(target));
		}
		sdk.m_scene->simulate(dt);
		CHECK(sdk.m_scene->fetchResults(true) && w.stepSimulation(dt,0)==1);
		match = match && actor->isSleeping()==!body.isActive();
		maximum = std::max(maximum,double((actor->getGlobalPose().p-toPx(body.getCenterOfMassPosition())).magnitude()));
		maximum = std::max(maximum,double((actor->getLinearVelocity()-toPx(body.getLinearVelocity())).magnitude()));
		maximum = std::max(maximum,double((actor->getAngularVelocity()-toPx(body.getAngularVelocity())).magnitude()));
	}
	actor->release();
	w.removeRigidBody(&body);
	std::cout << "runtime_kinematic frames=9 max_error=" << maximum << " sleep_match=" << match << std::endl;
	return match && maximum<kTolerance;
}

bool runtimeOracle(const std::string& mode)
{
	using namespace ArticulationHybridFixture;
	const float dt = .01f;
	const bool treeMode = mode.find("runtime_tree_")==0;
	const bool timer = mode.find("timer")!=std::string::npos;
	const bool energy = mode.find("energy")!=std::string::npos;
	const bool cap = mode.find("limit")!=std::string::npos;
	const bool mask = mode.find("gravity_off")!=std::string::npos;
	const bool spin = mode.find("spin")!=std::string::npos;
	const bool base = mode=="runtime_tree_base";
	const bool distributed = mode=="runtime_tree_substep";
	const bool stabilization = mode=="runtime_rigid_stabilization";
	const float gravity = timer || energy || spin || base || stabilization ? 0.f : 10.f;
	const float speed = timer || spin || base ? 0.f : (energy || stabilization ? .02f : 2.f);
	const int frames = timer || energy || stabilization ? 55 : 16;
	Sdk sdk;
	btPhysXArticulation tree;
	btPhysXArticulationTgsInput input;
	input.m_gravity = btVector3(gravity,0,0);
	input.m_externalForcesEveryPositionIteration = distributed;
	btSphereShape shape(.1f);
	btRigidBody rigid(1,0,&shape,btVector3(1,1,1));
	Scene scene;
	auto& world = scene.m_world;
	world.setGravity(input.m_gravity);
	PxRigidDynamic* actor = 0;
	std::vector<PxArticulationLink*> links;
	btPhysXMotionSettings motion;
	motion.m_linearDamping = timer || energy || stabilization ? 0 : 2;
	motion.m_angularDamping = 3;
	motion.m_maxLinearVelocity = cap ? 1 : 100;
	motion.m_maxAngularVelocity = spin ? 2 : 50;
	motion.m_disableGravity = mask;
	auto settings = treeMode ? btPhysXRuntimeSettings::articulation() : btPhysXRuntimeSettings();
	settings.m_enableStabilization = stabilization;
	const float initialCounter = energy || stabilization ? .09f : .25f;
	if (treeMode)
	{
		auto definitions = ArticulationStateFixture::slider(2);
		CHECK(tree.initialize(297,!spin,definitions).isOk());
		auto state = tree.getState();
		state.m_jointVelocity[0] = speed;
		if (spin) state.m_rootAngularVelocity = btVector3(4,0,0);
		CHECK(tree.setState(state).isOk());
		CHECK(setupTree(sdk,tree,definitions,links,&input));
		CHECK(tree.setRuntimeSettings(settings).isOk());
		for (int i=0; i<2; ++i) CHECK(tree.setLinkMotionSettings(i,motion).isOk());
		CHECK(world.addArticulation(tree,input).isOk());
		sdk.m_tree->setSleepThreshold(float(settings.m_sleepThreshold));
		sdk.m_tree->setWakeCounter(initialCounter);
		CHECK(tree.setWakeCounter(initialCounter).isOk());
	}
	else
	{
		CHECK(sdk.initialize(true,&input,false,stabilization));
		actor = sdk.m_physics->createRigidDynamic(PxTransform(PxIdentity));
		CHECK(actor);
		actor->setMass(1);
		actor->setMassSpaceInertiaTensor(PxVec3(1));
		actor->setSleepThreshold(float(settings.m_sleepThreshold));
		actor->setLinearVelocity(PxVec3(speed,0,0));
		actor->setAngularVelocity(PxVec3(spin ? 4.f : 0.f,0,0));
		sdk.m_scene->addActor(*actor);
		actor->setWakeCounter(initialCounter);
		world.addRigidBody(&rigid,1,0);
		CHECK(rigid.setPhysXRuntimeSettings(settings) && rigid.setPhysXMotionSettings(motion));
		CHECK(rigid.setPhysXVelocities(btVector3(speed,0,0),btVector3(spin ? 4 : 0,0,0)));
		CHECK(rigid.setPhysXWakeCounter(initialCounter));
	}
	for (int i=0; i<(treeMode?2:1); ++i)
	{
		PxRigidBody* body = treeMode ? static_cast<PxRigidBody*>(links[i]) : actor;
		body->setLinearDamping(float(motion.m_linearDamping));
		body->setAngularDamping(float(motion.m_angularDamping));
		body->setMaxLinearVelocity(float(motion.m_maxLinearVelocity));
		body->setMaxAngularVelocity(float(motion.m_maxAngularVelocity));
		body->setActorFlag(PxActorFlag::eDISABLE_GRAVITY,mask);
	}
	double positionError=0, velocityError=0, counterError=0;
	int sleepFrame=-1, nativeSleepFrame=-1;
	bool matched = true;
	for (int i=0;i<frames;++i)
	{
		if (timer && i == 35)
		{
			if (treeMode) { sdk.m_tree->wakeUp(); CHECK(world.wakeUpArticulation(tree).isOk()); }
			else { actor->wakeUp(); CHECK(rigid.wakeUpPhysX()); }
		}
		if (base && (i==3 || i==10))
		{
			const bool fixed = i==10;
			if (fixed)
			{
				sdk.m_tree->setRootLinearVelocity(PxVec3(0));
				auto s=tree.getState();
				s.m_rootLinearVelocity.setZero();
				CHECK(tree.setState(s).isOk());
			}
			sdk.m_tree->setArticulationFlag(PxArticulationFlag::eFIX_BASE,fixed);
			CHECK(world.setArticulationFixedBase(tree,fixed).isOk());
			if (!fixed)
			{
				sdk.m_tree->setRootLinearVelocity(PxVec3(0,1,0));
				auto s=tree.getState();
				s.m_rootLinearVelocity = btVector3(0,1,0);
				CHECK(tree.setState(s).isOk());
			}
		}
		sdk.m_scene->simulate(dt);
		CHECK(sdk.m_scene->fetchResults(true));
		CHECK(world.stepSimulation(dt,0)==1 && world.getArticulationStatus().isOk());
		const auto& r=treeMode?tree.getRuntime():rigid.getPhysXRuntime();
		const bool asleep=treeMode?sdk.m_tree->isSleeping():actor->isSleeping();
		const float wc=treeMode?sdk.m_tree->getWakeCounter():actor->getWakeCounter();
		if (r.m_sleeping && sleepFrame<0) sleepFrame=i;
		if (asleep && nativeSleepFrame<0) nativeSleepFrame=i;
		if (r.m_sleeping!=asleep) matched=false;
		counterError=std::max(counterError,std::abs(double(wc-r.m_wakeCounter)));
		for (int k=0;k<(treeMode?2:1);++k)
		{
			const PxRigidBody* body=treeMode?static_cast<PxRigidBody*>(links[k]):actor;
			const auto pose=treeMode?tree.getLinkState(k)->m_comWorld:rigid.getCenterOfMassTransform();
			const auto v=treeMode?tree.getLinkState(k)->m_linearVelocity:rigid.getLinearVelocity();
			const auto w=treeMode?tree.getLinkState(k)->m_angularVelocity:rigid.getAngularVelocity();
			const double p=(body->getGlobalPose().p-toPx(pose.getOrigin())).magnitude();
			const double lv=(body->getLinearVelocity()-toPx(v)).magnitude();
			const double av=(body->getAngularVelocity()-toPx(w)).magnitude();
			CHECK(std::isfinite(p) && std::isfinite(lv) && std::isfinite(av) && btConstraintScalarFinite(r.m_wakeCounter));
			positionError=std::max(positionError,p);
			velocityError=std::max(velocityError,std::max(lv,av));
		}
	}
	if (actor) { actor->release(); world.removeRigidBody(&rigid); }
	else CHECK(world.removeArticulation(tree).isOk());
	std::cout << mode << " frames=" << frames << " position=" << positionError << " velocity=" << velocityError
		<< " counter=" << counterError << " sleep=" << sleepFrame << " sdkSleep=" << nativeSleepFrame << '\n';
	return matched && positionError<kTolerance && velocityError<kTolerance && counterError<kTolerance;
}

bool treeFramesOracle(bool fixed)
{
    const auto defs=ArticulationStateFixture::rotationalBranch();
    const auto state=ArticulationStateFixture::rotationalState(!fixed,1);
    btPhysXArticulation tree;
    CHECK(tree.initialize(131,fixed,defs,&state).isOk());
    Sdk sdk;
    std::vector<PxArticulationLink*> links;
    CHECK(setupTree(sdk,tree,defs,links));
    Errors errors;
    for (int i=1;i<defs.size();++i)
    {
        const auto parent=ArticulationStateFixture::pose(btVector3(1,3,2),btScalar(.15*i),btVector3(.2,.3,-.1));
        const auto child=ArticulationStateFixture::pose(btVector3(-1,2,1),btScalar(-.23*i),btVector3(.1,-.4,.3));
        auto* joint=links[i]->getInboundJoint();
        joint->setParentPose(toPx(parent));
        joint->setChildPose(toPx(child));
        sdk.m_tree->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
        CHECK(tree.setJointFrames(i,parent,child).isOk());
        CHECK(compare(sdk,tree,links,errors));
    }
    return errors.report();
}

bool jointFramesOracle(bool world)
{
    Sdk sdk;
    CHECK(sdk.initialize(true,nullptr));
    const btTransform id=btTransform::getIdentity();
    const btVector3 axis(1,0,0), anchor(.25,-.125,.625);
    const btTransform poseA(btQuaternion(btVector3(0,0,1),btScalar(.35)),btVector3(-1,.5,0));
    const btTransform poseB(btQuaternion(axis,btScalar(-.125)),btVector3(2,0,-.5));
    const btTransform mass(btQuaternion(axis,btScalar(.75)),btVector3(.125,-.5,.25));
    btRigidBody a(1,0,0,btVector3(1,1,1)), b(1,0,0,btVector3(1,1,1));
    a.setCenterOfMassTransform(poseA*mass);
    b.setCenterOfMassTransform(poseB);
    a.setLinearVelocity(btVector3(1,2,3));
    b.setLinearVelocity(btVector3(-.25,2,-1));
    a.setAngularVelocity(btVector3(1,.5,-.75));
    b.setAngularVelocity(btVector3(.5,-1,2));
    auto& px=*sdk.m_physics;
    auto* p=px.createRigidDynamic(toPx(poseA));
    auto* q=world?nullptr:px.createRigidDynamic(toPx(poseB));
    CHECK(p && (world || q));
    p->setCMassLocalPose(toPx(mass));
    p->setLinearVelocity(toPx(a.getLinearVelocity()));
    p->setAngularVelocity(toPx(a.getAngularVelocity()));
    if (q)
    {
        q->setLinearVelocity(toPx(b.getLinearVelocity()));
        q->setAngularVelocity(toPx(b.getAngularVelocity()));
    }
    auto* ref=PxPrismaticJointCreate(px,p,PxTransform(PxIdentity),q,PxTransform(PxIdentity));
    CHECK(ref);
    std::unique_ptr<btPhysXPrismaticConstraint> j(world ?
        new btPhysXPrismaticConstraint(a,id,id) : new btPhysXPrismaticConstraint(a,b,id,id));
    CHECK(j->setActorToCom(0,mass.inverse()).isOk());
    Errors e;
    btPhysXJointKinematics result;
    const btVector3 axes[]={btVector3(2,-1,3),btVector3(-4,1,1),axis};
    for (int i=0;i<6;++i)
    {
        if (i==5)
        {
            CHECK(result.setLocalPose(*j,0,poseB));
            ref->setLocalPose(PxJointActorIndex::eACTOR0,toPx(poseB));
        }
        else
        {
            const PxVec3 pa=toPx(anchor), pxAxis=toPx(axes[i%3]);
            PxSetJointGlobalFrame(*ref,i==3?nullptr:&pa,i==4?nullptr:&pxAxis);
            CHECK(result.setGlobalFrame(*j,i==3?nullptr:&anchor,i==4?nullptr:&axes[i%3]));
        }
        CHECK(result.read(*j));
        e.pose(result.m_localPose[0],ref->getLocalPose(PxJointActorIndex::eACTOR0));
        e.pose(result.m_localPose[1],ref->getLocalPose(PxJointActorIndex::eACTOR1));
        e.pose(result.m_relativeTransform,ref->getRelativeTransform());
        e.linear=std::max(e.linear,error(result.m_relativeLinearVelocity,ref->getRelativeLinearVelocity()));
        e.angular=std::max(e.angular,error(result.m_relativeAngularVelocity,ref->getRelativeAngularVelocity()));
        e.joint(j->getVelocity(),ref->getVelocity());
        e.joint(j->getPosition(),ref->getPosition());
    }
    ref->release();
    if(q) q->release();
    p->release();
    return e.report();
}

#include "actor_events_native.inl"
#include "runtime_loads_native.inl"
#include "articulation_cache_native.inl"
#ifdef BT_TEST_PHYSX_THREE_PATH
#include "three_path_native.inl"
#endif
}

int main(int argc, char** argv)
{
#ifdef BT_TEST_PHYSX_THREE_PATH
	if (argc==2 && std::string(argv[1]).compare(0,9,"route_cx_")==0)
		return ThreePath::run(std::string(argv[1]).substr(6),threeOracle,nullptr,true) ? 0 : 1;
	if ((argc==2 || argc==3) && std::string(argv[1]).compare(0,6,"three_")==0)
		return ThreePath::run(std::string(argv[1]).substr(6),threeOracle,argc==3 ? argv[2] : nullptr) ? 0 : 1;
#endif
	if (argc != 2) return 2;
	const std::string scenario = argv[1];
	if (scenario=="tree_frames_fixed" || scenario=="tree_frames_floating") return treeFramesOracle(scenario=="tree_frames_fixed")?0:1;
	if (scenario=="frames_rigid" || scenario=="frames_world") return jointFramesOracle(scenario=="frames_world")?0:1;
	if (scenario.compare(0,6,"cache_")==0) return cacheOracle(scenario.substr(6))?0:1;
	if (scenario=="runtime_kinematic") return kinematicOracle()?0:1;
	if (scenario.compare(0,7,"events_")==0) return nativeActorEvents(scenario.substr(7))?0:1;
	if (scenario.compare(0,9,"disabled_")==0) return nativeDisable(scenario)?0:1;
	if (scenario.compare(0,6,"loads_")==0) return nativeLoads(scenario)?0:1;
	if (scenario.compare(0,8,"runtime_")==0) return runtimeOracle(scenario)?0:1;
	if (scenario.compare(0,4,"raw_")==0) return runRaw(scenario)?0:1;
	if (scenario.compare(0,8,"unified_")==0) return runUnified(scenario)?0:1;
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
