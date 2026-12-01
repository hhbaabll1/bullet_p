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
		m_physics = PxCreatePhysics(PX_PHYSICS_VERSION, *m_foundation, PxTolerancesScale(), false);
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

bool setupTree(Sdk& sdk, const btPhysXArticulation& tree, const btAlignedObjectArray<btPhysXArticulationLinkDesc>& definitions,
	std::vector<PxArticulationLink*>& links, const btPhysXArticulationTgsInput* input = 0)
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
		}
		if (i == 0) continue;
		PxArticulationJointReducedCoordinate& joint = *link->getInboundJoint();
		joint.setJointType(nativeType(desc.m_jointType));
		joint.setParentPose(toPx(desc.m_parentPose));
		joint.setChildPose(toPx(desc.m_childPose));
		// Zero per-axis parameters select the legacy friction branch in the CPU solver.
		if (input) joint.setFrictionCoefficient(0);
		for (int axis = 0; axis < 6; ++axis)
		{
			if (desc.m_motion[axis] == BT_CONSTRAINT_LOCKED) continue;
			joint.setMotion(nativeAxis(btConstraintAxis(axis)), desc.m_motion[axis] == BT_CONSTRAINT_LIMITED ?
				PxArticulationMotion::eLIMITED : PxArticulationMotion::eFREE);
			if (input)
			{
				const PxArticulationAxis::Enum native = nativeAxis(btConstraintAxis(axis));
				joint.setFrictionParams(native, PxJointFrictionParams(0, 0, 0));
				joint.setMaxJointVelocity(native, 10000);
				if (input->m_armature.size()) joint.setArmature(native, float(input->m_armature[tree.getDofIndex(i, btConstraintAxis(axis))]));
			}
		}
	}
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
	if (scenario != "root" && scenario != "fixed_links" && scenario != "fixed" && scenario != "floating" &&
		scenario != "fixed_state_write" && scenario != "angular_state_fixed" && scenario != "angular_state_floating") return 2;
	return run(scenario) ? 0 : 1;
}
