#include "BulletDynamics/ConstraintSolver/btPhysXContactInput.h"
#include <cstring>
#include <iostream>
#include <limits>

#define CHECK(condition) do { if (!(condition)) { std::cerr << __LINE__ << ": " << #condition << '\n'; return false; } } while (false)

namespace
{
bool near(btScalar a, btScalar b) { return btFabs(a - b) < btScalar(2e-6); }

btPhysXContactPairInput contact()
{
	btPhysXContactPairInput input;
	input.m_step = 1;
	input.m_endpoints[0].m_type = BT_PHYSX_CONTACT_DYNAMIC;
	input.m_endpoints[0].m_shape = btPhysXContactShapeRef(3, btConstraintObjectRef(1, BT_CONSTRAINT_RIGID_BODY));
	input.m_endpoints[1].m_shape = btPhysXContactShapeRef(5);
	input.m_points.push_back(btPhysXContactPoint());
	return input;
}

bool materials()
{
	btPhysXContactShapeMaterial a, b;
	a.m_values.m_staticFriction = btScalar(.6);
	a.m_values.m_dynamicFriction = btScalar(.4);
	b.m_values.m_staticFriction = btScalar(.8);
	b.m_values.m_dynamicFriction = btScalar(.7);
	a.m_values.m_restitution = btScalar(.2);
	b.m_values.m_restitution = btScalar(.6);
	a.m_values.m_damping = 3;
	b.m_values.m_damping = 8;
	const btScalar staticFriction[] = {btScalar(.7), btScalar(.6), btScalar(.48), btScalar(.8)};
	const btScalar dynamicFriction[] = {btScalar(.55), btScalar(.4), btScalar(.28), btScalar(.7)};
	const btScalar restitution[] = {btScalar(.4), btScalar(.2), btScalar(.12), btScalar(.6)};
	const btScalar damping[] = {btScalar(5.5), 3, 24, 8};
	btPhysXContactMaterial out;
	for (int mode = BT_PHYSX_CONTACT_AVERAGE; mode <= BT_PHYSX_CONTACT_MAX; ++mode)
	{
		b.m_restitutionCombine = b.m_frictionCombine = b.m_dampingCombine = btPhysXContactCombineMode(mode);
		CHECK(btCombinePhysXContactMaterials(a, b, out).isOk());
		CHECK(near(out.m_staticFriction, staticFriction[mode]) && near(out.m_dynamicFriction, dynamicFriction[mode]));
		CHECK(near(out.m_restitution, restitution[mode]) && near(out.m_damping, damping[mode]));
		CHECK(out.getSpringMode() == BT_CONSTRAINT_NO_SPRING);
	}
	a.m_frictionCombine = BT_PHYSX_CONTACT_MAX;
	b.m_frictionCombine = BT_PHYSX_CONTACT_MIN;
	a.m_values.m_dynamicFriction = btScalar(.9);
	CHECK(btCombinePhysXContactMaterials(a, b, out).isOk());
	CHECK(near(out.m_staticFriction, btScalar(.9)) && near(out.m_dynamicFriction, btScalar(.9)));
	a.m_values.m_flags = BT_PHYSX_CONTACT_DISABLE_FRICTION;
	CHECK(btCombinePhysXContactMaterials(a, b, out).isOk());
	CHECK(out.m_flags == (BT_PHYSX_CONTACT_DISABLE_FRICTION | BT_PHYSX_CONTACT_DISABLE_STRONG_FRICTION));
	CHECK(out.m_staticFriction == 0 && out.m_dynamicFriction == 0);
	b.m_values.m_restitution = -10;
	a.m_values.m_damping = 12;
	CHECK(btCombinePhysXContactMaterials(a, b, out).isOk());
	CHECK(out.getSpringMode() == BT_CONSTRAINT_FORCE_SPRING && out.m_restitution == -10 && out.m_damping == 12);
	a.m_values.m_restitution = -4;
	b.m_restitutionCombine = BT_PHYSX_CONTACT_MULTIPLY;
	b.m_dampingCombine = BT_PHYSX_CONTACT_MIN;
	CHECK(btCombinePhysXContactMaterials(a, b, out).isOk());
	CHECK(out.getSpringMode() == BT_CONSTRAINT_FORCE_SPRING && out.m_restitution == -40 && out.m_damping == 8);
	b.m_values.m_flags = BT_PHYSX_CONTACT_ACCELERATION_SPRING;
	CHECK(btCombinePhysXContactMaterials(a, b, out).isOk());
	CHECK(out.getSpringMode() == BT_CONSTRAINT_ACCELERATION_SPRING && out.m_restitution == -10 && out.m_damping == 8);
	b.m_values.m_damping = -1;
	CHECK(btCombinePhysXContactMaterials(a, b, out).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	CHECK(out.m_damping == 8 && out.m_restitution == -10);
	b.m_values.m_flags = 0;
	b.m_values.m_damping = 1;
	a.m_values.m_restitution = -std::numeric_limits<btScalar>::max();
	CHECK(btCombinePhysXContactMaterials(a, b, out).m_code == BT_CONSTRAINT_INVALID_PARAMETER && out.m_restitution == -10);
	std::cout << "combine_modes=4 negative_stiffness=ok mixed_damping=ok material_flags=ok\n";
	return true;
}

bool frame()
{
	btPhysXContactPairInput input = contact();
	btPhysXContactEndpoint& a = input.m_endpoints[0];
	btPhysXContactEndpoint& b = input.m_endpoints[1];
	a.m_contactOffset = btScalar(.07);
	a.m_restOffset = btScalar(-.02);
	b.m_contactOffset = btScalar(.05);
	b.m_restOffset = btScalar(.01);
	a.m_maxContactImpulse = 2;
	b.m_maxContactImpulse = 3;
	a.m_torsionalPatchRadius = btScalar(.04);
	b.m_minTorsionalPatchRadius = btScalar(.05);
	b.m_offsetSlop = btScalar(.005);
	a.m_inverseInertiaScale = btScalar(.3);
	input.m_maxCCDSeparation = btScalar(.08);
	input.m_points[0].m_separation = btScalar(.2);
	input.m_points[0].m_faceIndex[1] = 12;
	input.m_points[0].m_material.m_restitution = -42;
	input.m_points[0].m_material.m_staticFriction = btScalar(.1);
	input.m_points[0].m_material.m_dynamicFriction = btScalar(.2);  // A resolved override is copied as given.
	btPhysXContactPoint point;
	point.m_hasMaxImpulse = true;
	point.m_maxImpulse = 0;
	point.m_normal.setZero();  // Ignored by the stream.
	input.m_points.push_back(point);
	point.m_normal.setValue(0, 1, 0);
	point.m_targetVelocity.setX(2);
	point.m_maxImpulse = 4;
	input.m_points.push_back(point);

	btPhysXContactFrame out;
	CHECK(btBuildPhysXContactFrame(input, out).isOk());
	CHECK(out.m_input.m_step == 1 && out.m_input.m_points.size() == 2);
	CHECK(out.m_input.m_disableStrongFriction && out.m_input.m_hasTargetVelocity);
	CHECK(near(out.m_contactDistance, btScalar(.12)) && near(out.m_restDistance, btScalar(-.01)));
	CHECK(near(out.m_torsionalPatchRadius, a.m_torsionalPatchRadius) && near(out.m_minTorsionalPatchRadius, b.m_minTorsionalPatchRadius));
	CHECK(out.m_offsetSlop == b.m_offsetSlop && out.m_maxImpulse == 2 && out.m_input.m_maxCCDSeparation == input.m_maxCCDSeparation);
	CHECK(out.m_input.m_endpoints[0].m_inverseInertiaScale == a.m_inverseInertiaScale);
	CHECK(out.m_sourceIndices[0] == 0 && out.m_sourceIndices[1] == 2);
	CHECK(out.m_input.m_points[0].m_faceIndex[1] == 12 && out.m_input.m_points[0].m_faceIndex[0] == UINT32_MAX);
	CHECK(out.m_input.m_points[0].m_maxImpulse == 2 && out.m_input.m_points[1].m_maxImpulse == 4);
	CHECK(out.m_input.m_points[0].m_separation == btScalar(.2) && out.m_input.m_points[0].m_material.m_restitution == -42);
	CHECK(out.m_input.m_points[0].m_material.m_staticFriction == btScalar(.1));

	input.m_points[2].m_normal.setValue(0, 2, 0);
	CHECK(btBuildPhysXContactFrame(input, out).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	CHECK(out.m_input.m_points[1].m_normal == btVector3(0, 1, 0));
	input.m_points[2].m_maxImpulse = 0;
	CHECK(btBuildPhysXContactFrame(input, out).isOk() && out.m_input.m_points.size() == 1);
	CHECK(out.m_input.m_disableStrongFriction && out.m_input.m_hasTargetVelocity);
	input.m_points.resize(0);
	input.m_hasTargetVelocity = true;
	CHECK(btBuildPhysXContactFrame(input, out).isOk() && out.m_input.m_disableStrongFriction && !out.m_input.m_points.size());
	input.m_hasTargetVelocity = false;
	input.m_points.resize(BT_PHYSX_CONTACT_MAX_POINTS, btPhysXContactPoint());
	CHECK(btBuildPhysXContactFrame(input, out).isOk() && out.m_input.m_points.size() == BT_PHYSX_CONTACT_MAX_POINTS);
	input.m_points.push_back(btPhysXContactPoint());
	CHECK(btBuildPhysXContactFrame(input, out).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	std::cout << "contact_distance=.12 rest_distance=-.01 retained_points=2 explicit_limit_overrides_body=1\n";
	return true;
}

bool endpoints()
{
	btPhysXContactPairInput input = contact();
	btPhysXContactFrame out;
	CHECK(btBuildPhysXContactFrame(input, out).isOk());
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_KINEMATIC;
	CHECK(btBuildPhysXContactFrame(input, out).m_index == 1);
	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(2, BT_CONSTRAINT_RIGID_BODY);
	CHECK(btBuildPhysXContactFrame(input, out).isOk());
	input.m_endpoints[0].m_type = BT_PHYSX_CONTACT_ARTICULATION;
	CHECK(btBuildPhysXContactFrame(input, out).m_index == 0);
	input.m_endpoints[0].m_shape.m_object = btConstraintObjectRef(23, BT_CONSTRAINT_MULTIBODY_LINK, -1);
	CHECK(btBuildPhysXContactFrame(input, out).isOk());
	input.m_endpoints[1].m_type = BT_PHYSX_CONTACT_ARTICULATION;
	input.m_endpoints[1].m_shape.m_object = btConstraintObjectRef(23, BT_CONSTRAINT_MULTIBODY_LINK, 3);
	CHECK(btBuildPhysXContactFrame(input, out).isOk());
	input.m_endpoints[1].m_shape.m_object.m_id = 24;
	CHECK(btBuildPhysXContactFrame(input, out).isOk());
	input.m_endpoints[1].m_shape.m_object.m_link = -2;
	CHECK(btBuildPhysXContactFrame(input, out).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	CHECK(out.m_key.m_shapes[1].m_object.m_link == 3);
	input.m_endpoints[1] = input.m_endpoints[0];
	CHECK(btBuildPhysXContactFrame(input, out).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	input.m_endpoints[1].m_shape.m_shapeId += 1;
	input.m_endpoints[1].m_restOffset = input.m_endpoints[1].m_contactOffset;
	CHECK(btBuildPhysXContactFrame(input, out).m_code == BT_CONSTRAINT_INVALID_PARAMETER);
	return true;
}

bool patchCache()
{
	btPhysXContactPairInput input = contact();
	btPhysXContactFrame out;
	CHECK(btBuildPhysXContactFrame(input, out).isOk());
	btAlignedObjectArray<btPhysXContactPatchState> patches;
	patches.resize(4);
	patches[0].m_anchorCount = 2;
	patches[0].m_localAnchors[0][1].setValue(1, 2, 3);
	patches[1].m_anchorCount = 1;
	patches[1].m_broken = true;
	patches[2].m_anchorCount = 1;
	patches[2].m_material.m_flags = BT_PHYSX_CONTACT_DISABLE_STRONG_FRICTION;
	btPhysXContactPatchCache cache;
	CHECK(!cache.previousPatches(out) && cache.commit(out, patches).isOk());
	CHECK(cache.commit(out, patches).m_code == BT_CONSTRAINT_STALE_FRAME);
	input.m_step = 2;
	CHECK(btBuildPhysXContactFrame(input, out).isOk());
	const btAlignedObjectArray<btPhysXContactPatchState>* previous = cache.previousPatches(out);
	CHECK(previous && previous->size() == 1 && (*previous)[0].m_anchorCount == 2);
	CHECK((*previous)[0].m_localAnchors[0][1] == btVector3(1, 2, 3));
	patches[0].m_anchorCount = 3;
	CHECK(cache.commit(out, patches).m_code == BT_CONSTRAINT_INVALID_PARAMETER && cache.previousPatches(out));
	patches[0].m_anchorCount = 2;
	++input.m_endpoints[0].m_shape.m_revision;
	CHECK(btBuildPhysXContactFrame(input, out).isOk() && !cache.previousPatches(out));
	--input.m_endpoints[0].m_shape.m_revision;
	btSwap(input.m_endpoints[0], input.m_endpoints[1]);
	CHECK(btBuildPhysXContactFrame(input, out).isOk() && !cache.previousPatches(out));
	btSwap(input.m_endpoints[0], input.m_endpoints[1]);
	input.m_hasTargetVelocity = true;
	CHECK(btBuildPhysXContactFrame(input, out).isOk() && !cache.previousPatches(out));
	input.m_hasTargetVelocity = false;
	++input.m_step;
	CHECK(btBuildPhysXContactFrame(input, out).isOk() && !cache.previousPatches(out));  // Gap.
	CHECK(cache.commit(out, patches).isOk());
	++input.m_step;
	CHECK(btBuildPhysXContactFrame(input, out).isOk() && cache.previousPatches(out));
	cache.invalidate();
	CHECK(!cache.previousPatches(out));
	CHECK(cache.commit(out, patches).isOk());
	++input.m_step;
	input.m_points.resize(0);
	CHECK(btBuildPhysXContactFrame(input, out).isOk());
	CHECK(!cache.previousPatches(out) && cache.commit(out, patches).isOk());
	++input.m_step;
	input.m_points.push_back(btPhysXContactPoint());
	CHECK(btBuildPhysXContactFrame(input, out).isOk() && !cache.previousPatches(out));
	std::cout << "patch_retained=1 broken_disabled_empty_removed=1 gap_revision_order_checked=1\n";
	return true;
}
}

int main(int argc, char** argv)
{
	const struct { const char* name; bool (*run)(); } cases[] = {
		{"materials", materials}, {"frame", frame}, {"endpoints", endpoints}, {"patch_cache", patchCache}
	};
	if (argc == 2)
		for (const auto& test : cases)
			if (std::strcmp(argv[1], test.name) == 0) return test.run() ? 0 : 1;
	return 2;
}
