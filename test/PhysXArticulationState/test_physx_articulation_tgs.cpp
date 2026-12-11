#include "articulation_state_fixture.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationTgs.h"
#include <cstring>
#include <iostream>
#include <limits>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
const btScalar kTolerance = btScalar(2e-5);
bool near(btScalar a, btScalar b) { return btFabs(a - b) < kTolerance; }
bool near(const btVector3& a, const btVector3& b) { return (a - b).length() < kTolerance; }

btAlignedObjectArray<btPhysXArticulationLinkDesc> slider()
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(2);
	links[1].m_parentIndex = 0;
	links[1].m_jointType = BT_CONSTRAINT_ART_PRISMATIC;
	links[1].m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_FREE;
	links[1].m_mass = 4;
	return links;
}

bool wholeTreeResponse()
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links = slider();
	links[1].m_mass = 2;
	links.resize(4);
	links[2] = links[1];
	links[2].m_parentIndex = links[3].m_parentIndex = 1;
	links[2].m_mass = 3;
	links[3].m_mass = 5;
	btPhysXArticulation tree;
	CHECK(tree.initialize(10, true, links).isOk());
	btAlignedObjectArray<btScalar> armature, jointImpulse;
	armature.push_back(2);
	armature.push_back(1);
	jointImpulse.push_back(1);
	jointImpulse.push_back(2);
	btAlignedObjectArray<btSpatialForceVector> linkImpulse;
	linkImpulse.resize(4);
	linkImpulse[0].setVector(btVector3(0, 4, 2), btVector3(-2, 6, 1));
	linkImpulse[2].setLinear(btVector3(4, 0, 0));
	linkImpulse[3].setLinear(btVector3(-2, 0, 0));
	btPhysXArticulationResponse factor;
	CHECK(factor.prepare(tree, armature).isOk());
	btPhysXArticulationVelocityDelta result;
	CHECK(factor.computeImpulseResponse(linkImpulse, jointImpulse, result).isOk());
	// M = [12 3; 3 4], J^T P + jointImpulse = [3 6].
	CHECK(near(result.m_joints[0], btScalar(-2.0 / 13)) && near(result.m_joints[1], btScalar(21.0 / 13)));
	CHECK(near(result.m_links[0].getLinear(), btVector3(0, 0, 0)));
	CHECK(near(result.m_links[2].getLinear(), btVector3(btScalar(19.0 / 13), 0, 0)));
	CHECK(near(result.m_links[3].getLinear(), btVector3(btScalar(-2.0 / 13), 0, 0)));
	return true;
}

bool forceTiming()
{
	const btAlignedObjectArray<btPhysXArticulationLinkDesc> links = slider();
	btPhysXArticulationState initial;
	initial.m_jointPosition.push_back(btScalar(.2));
	initial.m_jointVelocity.push_back(btScalar(.7));
	initial.m_rootAngularVelocity.setValue(3, -2, 1);
	initial.m_rootLinearVelocity.setValue(4, -5, 6);
	btPhysXArticulationTgsInput input;
	input.m_gravity.setValue(-2, 0, 0);
	input.m_armature.push_back(2);
	input.m_jointForces.push_back(2);
	input.m_linkForces.resize(2);
	input.m_linkForces[1].setLinear(btVector3(4, 0, 0));
	const btScalar dt = btScalar(.24);
	const btScalar acceleration = btScalar(-1.0 / 3);
	for (int perPosition = 0; perPosition < 2; ++perPosition)
	{
		input.m_externalForcesEveryPositionIteration = perPosition != 0;
		btPhysXArticulation tree;
		// Compare the external-force integration in isolation.
		tree.setUseNativeJointDefaults(false);
		CHECK(tree.initialize(11, true, links, &initial).isOk());
		btPhysXArticulationTgs tgs;
		CHECK(tgs.step(tree, dt, input).isOk());
		const btPhysXArticulationState& result = tree.getState();
		const btScalar forceFactor = perPosition ? btScalar(5.0 / 8) : btScalar(1);
		CHECK(near(result.m_jointPosition[0], initial.m_jointPosition[0] + initial.m_jointVelocity[0] * dt + acceleration * dt * dt * forceFactor));
		CHECK(near(result.m_jointVelocity[0], initial.m_jointVelocity[0] + acceleration * dt));
		CHECK(result.m_rootPose == initial.m_rootPose);
		CHECK(near(result.m_rootLinearVelocity, btVector3(0, 0, 0)) && near(result.m_rootAngularVelocity, btVector3(0, 0, 0)));
	}
	return true;
}

bool floatingBase()
{
	btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
	links.resize(1);
	links[0].m_mass = 2;
	links[0].m_inertia.setValue(3, 4, 5);
	links[0].m_comLocalPose = ArticulationStateFixture::pose(btVector3(0, 0, 1), SIMD_HALF_PI, btVector3(1, 0, 0));
	btPhysXArticulation tree;
	CHECK(tree.initialize(12, false, links).isOk());
	btAlignedObjectArray<btSpatialForceVector> impulse;
	impulse.resize(1);
	impulse[0].setVector(btVector3(0, 3, 0), btVector3(1, 2, 3));
	btPhysXArticulationResponse factor;
	btPhysXArticulationVelocityDelta delta;
	CHECK(factor.prepare(tree).isOk());
	CHECK(factor.computeImpulseResponse(impulse, btAlignedObjectArray<btScalar>(), delta).isOk());
	CHECK(near(delta.m_links[0].getAngular(), btVector3(0, 1, 0)));
	CHECK(near(delta.m_links[0].getLinear(), btVector3(btScalar(.5), 1, btScalar(1.5))));
	btPhysXArticulationState spun = tree.getState();
	spun.m_rootAngularVelocity.setValue(0, 0, 2);
	CHECK(tree.setState(spun).isOk());
	btPhysXArticulationTgs tgs;
	btPhysXArticulationTgsInput input;
	input.m_positionIterations = 1;
	CHECK(tgs.step(tree, btScalar(.6), input).isOk());
	CHECK(near(tree.getLinkState(0)->m_comWorld.getOrigin(), btVector3(1, 0, 0)));
	CHECK(near(tree.getState().m_rootPose.getBasis().getColumn(0), btVector3(btCos(btScalar(1.2)), btSin(btScalar(1.2)), 0)));
	CHECK(near(tree.getState().m_rootAngularVelocity, spun.m_rootAngularVelocity));
	return true;
}

void measureLinearMomentum(const btPhysXArticulation& tree, btVector3& momentum, btVector3& center, btScalar& mass)
{
	momentum.setZero();
	center.setZero();
	mass = 0;
	for (int i = 0; i < tree.getLinkCount(); ++i)
	{
		const btScalar linkMass = tree.getLink(i)->m_mass;
		momentum += tree.getLinkState(i)->m_linearVelocity * linkMass;
		center += tree.getLinkState(i)->m_comWorld.getOrigin() * linkMass;
		mass += linkMass;
	}
	center /= mass;
}

bool floatingMomentum()
{
	btPhysXArticulation tree;
	const btPhysXArticulationState initial = ArticulationStateFixture::state(3, true, 1);
	CHECK(tree.initialize(12, false, ArticulationStateFixture::freeBranch(), &initial).isOk());
	btVector3 initialMomentum, initialCenter;
	btScalar mass;
	measureLinearMomentum(tree, initialMomentum, initialCenter, mass);
	btPhysXArticulationTgs tgs;
	btPhysXArticulationTgsInput input;
	const btScalar dt = btScalar(1.0 / 60);
	CHECK(tgs.step(tree, dt, input).isOk());
	btVector3 momentum, center;
	measureLinearMomentum(tree, momentum, center, mass);
	CHECK(near(momentum, initialMomentum));
	CHECK(near(center, initialCenter + initialMomentum * (dt / mass)));
	return true;
}

bool phases()
{
	btPhysXArticulation tree;
	CHECK(tree.initialize(13, true, slider()).isOk());
	btPhysXArticulationTgs tgs;
	btPhysXArticulationTgsInput input;
	input.m_positionIterations = 2;
	CHECK(tgs.begin(tree, 1, input).isOk());
	CHECK(tgs.finish().m_code == BT_CONSTRAINT_STALE_FRAME);
	CHECK(tgs.getPhase() == btPhysXArticulationTgs::Position && tgs.startIteration().isOk());
	btAlignedObjectArray<btScalar> jointImpulse;
	jointImpulse.push_back(4);
	const btAlignedObjectArray<btSpatialForceVector> noLinks;
	CHECK(tgs.applyImpulse(noLinks, jointImpulse).isOk() && tgs.endIteration().isOk());
	CHECK(near(tgs.getWorkingState().m_jointPosition[0], btScalar(.5)));
	CHECK(tgs.startIteration().isOk() && tgs.endIteration().isOk());
	CHECK(tgs.getPhase() == btPhysXArticulationTgs::Velocity && tgs.startIteration().isOk());
	jointImpulse[0] = -2;
	CHECK(tgs.applyImpulse(noLinks, jointImpulse).isOk());
	CHECK(near(tgs.getLinkVelocity(1)->getLinear().x(), btScalar(.5)));
	CHECK(tgs.endIteration().isOk() && tgs.getPhase() == btPhysXArticulationTgs::Writeback);
	CHECK(near(tree.getState().m_jointPosition[0], 0) && near(tree.getState().m_jointVelocity[0], 0));
	CHECK(tgs.finish().isOk() && tgs.getPhase() == btPhysXArticulationTgs::Idle);
	CHECK(near(tree.getState().m_jointPosition[0], 1) && near(tree.getState().m_jointVelocity[0], btScalar(.5)));
	return true;
}

bool invalidInputs()
{
	btPhysXArticulation tree;
	CHECK(tree.initialize(14, true, slider()).isOk());
	btPhysXArticulationTgs tgs;
	btPhysXArticulationTgsInput input;
	CHECK(tgs.begin(tree, 0, input).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	input.m_positionIterations = 256;
	CHECK(tgs.begin(tree, 1, input).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	input.m_positionIterations = 1;
	input.m_armature.push_back(-1);
	CHECK(tgs.begin(tree, 1, input).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	input.m_armature.clear();
	input.m_linkForces.resize(1);
	CHECK(tgs.begin(tree, 1, input).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	input.m_linkForces.clear();
	CHECK(tgs.begin(tree, 1, input).isOk());
	CHECK(tgs.startIteration().isOk());
	btAlignedObjectArray<btScalar> badJoint;
	badJoint.push_back(std::numeric_limits<btScalar>::infinity());
	CHECK(tgs.applyImpulse(btAlignedObjectArray<btSpatialForceVector>(), badJoint).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	CHECK(near(tgs.getWorkingState().m_jointVelocity[0], 0));
	btPhysXArticulationState edited = tree.getState();
	edited.m_jointPosition[0] = 9;
	CHECK(tree.setState(edited).isOk());
	CHECK(tgs.endIteration().m_code == BT_CONSTRAINT_STALE_FRAME);
	CHECK(tgs.finish().m_code == BT_CONSTRAINT_STALE_FRAME && near(tree.getState().m_jointPosition[0], 9));
	CHECK(tgs.begin(tree, 1, input).isOk());
	tgs.cancel();
	CHECK(tgs.getPhase() == btPhysXArticulationTgs::Idle);
	btAlignedObjectArray<btPhysXArticulationLinkDesc> limited = slider();
	limited[1].m_motion[BT_CONSTRAINT_X] = BT_CONSTRAINT_LIMITED;
	CHECK(tree.initialize(14, true, limited).isOk());
	CHECK(tgs.step(tree, 1, input).isOk());
	CHECK(near(tree.getState().m_jointPosition[0], 0));
	return true;
}

bool restore()
{
	btPhysXArticulation tree, restored;
	const btPhysXArticulationState initial = ArticulationStateFixture::state(3, true, 2);
	CHECK(tree.initialize(15, false, ArticulationStateFixture::freeBranch(), &initial).isOk());
	btPhysXArticulationTgs tgs;
	btPhysXArticulationTgsInput input;
	input.m_gravity.setValue(0, btScalar(-9.8), 0);
	CHECK(tgs.step(tree, btScalar(1.0 / 60), input).isOk());
	btAlignedObjectArray<unsigned char> bytes, a, b;
	CHECK(tree.writeBinary(bytes).isOk() && restored.readBinary(&bytes[0], bytes.size()).isOk());
	CHECK(tgs.step(tree, btScalar(1.0 / 60), input).isOk() && tgs.step(restored, btScalar(1.0 / 60), input).isOk());
	CHECK(tree.writeBinary(a).isOk() && restored.writeBinary(b).isOk());
	CHECK(a.size() == b.size() && std::memcmp(&a[0], &b[0], a.size()) == 0);
	return true;
}
}

int main(int argc, char** argv)
{
	struct Case { const char* name; bool (*run)(); };
	const Case cases[] = {{"response", wholeTreeResponse}, {"force_timing", forceTiming}, {"floating_base", floatingBase}, {"momentum", floatingMomentum},
		{"phases", phases}, {"validation", invalidInputs}, {"restore", restore}};
	if (argc == 2)
		for (const Case& test : cases)
			if (std::strcmp(test.name, argv[1]) == 0) return test.run() ? 0 : 1;
	return 2;
}
