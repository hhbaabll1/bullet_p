/* Shared PhysX-style contact input and patch state. Bullet zlib license. */
#include "btPhysXContactInput.h"

namespace
{
const unsigned int frictionDisableFlags = BT_PHYSX_CONTACT_DISABLE_FRICTION | BT_PHYSX_CONTACT_DISABLE_STRONG_FRICTION;
const unsigned int knownMaterialFlags = frictionDisableFlags | BT_PHYSX_CONTACT_ACCELERATION_SPRING;

btConstraintStatus invalid(const char* message, int index = -1)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, message, index);
}

bool nonNegative(btScalar value)
{
	return value >= 0 && btConstraintScalarFinite(value);
}

bool validMaterial(const btPhysXContactMaterial& material)
{
	return nonNegative(material.m_staticFriction) && nonNegative(material.m_dynamicFriction) &&
		btConstraintScalarFinite(material.m_restitution) && material.m_restitution <= 1 &&
		nonNegative(material.m_damping) && !(material.m_flags & ~knownMaterialFlags);
}

bool validShapeMaterial(const btPhysXContactShapeMaterial& material)
{
	return validMaterial(material.m_values) && unsigned(material.m_frictionCombine) <= BT_PHYSX_CONTACT_MAX &&
		unsigned(material.m_restitutionCombine) <= BT_PHYSX_CONTACT_MAX &&
		unsigned(material.m_dampingCombine) <= BT_PHYSX_CONTACT_MAX;
}

btScalar combine(btScalar a, btScalar b, btPhysXContactCombineMode mode)
{
	switch (mode)
	{
		case BT_PHYSX_CONTACT_MIN: return btMin(a, b);
		case BT_PHYSX_CONTACT_MULTIPLY: return a * b;
		case BT_PHYSX_CONTACT_MAX: return btMax(a, b);
		default: return btScalar(.5) * (a + b);
	}
}

bool validEndpoint(const btPhysXContactEndpoint& endpoint)
{
	const btConstraintObjectRef& object = endpoint.m_shape.m_object;
	if (!endpoint.m_shape.m_shapeId || unsigned(endpoint.m_type) > BT_PHYSX_CONTACT_ARTICULATION) return false;
	if (endpoint.m_type == BT_PHYSX_CONTACT_ARTICULATION)
	{
		if (object.m_domain != BT_CONSTRAINT_MULTIBODY_LINK || !object.m_id || object.m_link < -1) return false;
	}
	else
	{
		const bool world = endpoint.m_type == BT_PHYSX_CONTACT_STATIC && object.m_domain == BT_CONSTRAINT_WORLD && !object.m_id;
		const bool rigid = object.m_domain == BT_CONSTRAINT_RIGID_BODY && object.m_id != 0;
		if (object.m_link != -1 || (!world && !rigid)) return false;
	}
	return nonNegative(endpoint.m_contactOffset) && btConstraintScalarFinite(endpoint.m_restOffset) &&
		endpoint.m_contactOffset > endpoint.m_restOffset && nonNegative(endpoint.m_torsionalPatchRadius) &&
		nonNegative(endpoint.m_minTorsionalPatchRadius) && nonNegative(endpoint.m_maxContactImpulse) &&
		nonNegative(endpoint.m_maxDepenetrationVelocity) && nonNegative(endpoint.m_offsetSlop) &&
		nonNegative(endpoint.m_inverseMassScale) && nonNegative(endpoint.m_inverseInertiaScale);
}

bool unitNormal(const btVector3& normal)
{
	return btConstraintVectorFinite(normal) && btFabs(normal.length() - 1) < btScalar(1e-3);
}

bool validPatch(const btPhysXContactPatchState& patch)
{
	if (!validMaterial(patch.m_material) || patch.m_anchorCount < 0 || patch.m_anchorCount > 2) return false;
	if (!patch.m_anchorCount) return true;
	if (!(btFabs(patch.m_relativeRotation.length2() - 1) < btScalar(2e-3))) return false;
	for (int endpoint = 0; endpoint < 2; ++endpoint)
	{
		if (!unitNormal(patch.m_localNormal[endpoint])) return false;
		for (int anchor = 0; anchor < patch.m_anchorCount; ++anchor)
			if (!btConstraintVectorFinite(patch.m_localAnchors[endpoint][anchor])) return false;
	}
	return true;
}

bool mayReusePatches(const btPhysXContactFrame& frame)
{
	return frame.m_input.m_points.size() && !frame.m_input.m_disableStrongFriction;
}
}

btConstraintStatus btCombinePhysXContactMaterials(const btPhysXContactShapeMaterial& a,
	const btPhysXContactShapeMaterial& b, btPhysXContactMaterial& out)
{
	if (!validShapeMaterial(a) || !validShapeMaterial(b)) return invalid("invalid contact shape material");
	const btPhysXContactMaterial& x = a.m_values;
	const btPhysXContactMaterial& y = b.m_values;
	btPhysXContactMaterial next;
	next.m_flags = x.m_flags | y.m_flags;

	const btConstraintSpringMode modeA = x.getSpringMode();
	const btConstraintSpringMode modeB = y.getSpringMode();
	if (modeA != BT_CONSTRAINT_NO_SPRING && modeB != BT_CONSTRAINT_NO_SPRING && modeA != modeB)
	{
		const btPhysXContactMaterial& acceleration = modeA == BT_CONSTRAINT_ACCELERATION_SPRING ? x : y;
		next.m_restitution = acceleration.m_restitution;
		next.m_damping = acceleration.m_damping;
	}
	else
	{
		// Mixed compliant and hard materials take the negative restitution
		// and the greater damping in the pinned material combiner.
		const bool oneCompliant = (x.m_restitution < 0) != (y.m_restitution < 0);
		const btPhysXContactCombineMode restitutionMode = oneCompliant ? BT_PHYSX_CONTACT_MIN :
			btMax(a.m_restitutionCombine, b.m_restitutionCombine);
		const btPhysXContactCombineMode dampingMode = oneCompliant ? BT_PHYSX_CONTACT_MAX :
			btMax(a.m_dampingCombine, b.m_dampingCombine);
		next.m_restitution = combine(x.m_restitution, y.m_restitution, restitutionMode);
		if (x.m_restitution < 0 && y.m_restitution < 0 && restitutionMode == BT_PHYSX_CONTACT_MULTIPLY)
			next.m_restitution = -next.m_restitution;
		next.m_damping = combine(x.m_damping, y.m_damping, dampingMode);
	}

	if (next.m_flags & BT_PHYSX_CONTACT_DISABLE_FRICTION)
		next.m_flags |= BT_PHYSX_CONTACT_DISABLE_STRONG_FRICTION;
	else
	{
		const btPhysXContactCombineMode frictionMode = btMax(a.m_frictionCombine, b.m_frictionCombine);
		next.m_dynamicFriction = combine(x.m_dynamicFriction, y.m_dynamicFriction, frictionMode);
		next.m_staticFriction = btMax(combine(x.m_staticFriction, y.m_staticFriction, frictionMode), next.m_dynamicFriction);
	}
	if (!validMaterial(next)) return invalid("combined contact material overflow");
	out = next;
	return btConstraintStatus();
}

btConstraintStatus btBuildPhysXContactFrame(const btPhysXContactPairInput& input, btPhysXContactFrame& out)
{
	const btPhysXContactSolverParameters& parameters = input.m_parameters;
	if (!input.m_step || !nonNegative(parameters.m_bounceThresholdVelocity) || parameters.m_bounceThresholdVelocity == 0 ||
		!nonNegative(parameters.m_frictionOffsetThreshold) || !nonNegative(parameters.m_frictionCorrelationDistance) ||
		parameters.m_frictionCorrelationDistance == 0 || !btConstraintScalarFinite(input.m_maxCCDSeparation) ||
		!nonNegative(input.m_speculativeInflation))
		return invalid("invalid contact frame parameters");

	const btPhysXContactEndpoint& a = input.m_endpoints[0];
	const btPhysXContactEndpoint& b = input.m_endpoints[1];
	for (int endpoint = 0; endpoint < 2; ++endpoint)
		if (!validEndpoint(input.m_endpoints[endpoint])) return invalid("invalid contact endpoint", endpoint);
	if (a.m_shape.m_shapeId == b.m_shape.m_shapeId && a.m_shape.m_object == b.m_shape.m_object)
		return invalid("contact pair requires distinct shapes");

	btPhysXContactFrame next;
	next.m_key.m_shapes[0] = a.m_shape;
	next.m_key.m_shapes[1] = b.m_shape;
	next.m_contactDistance = a.m_contactOffset + b.m_contactOffset + input.m_speculativeInflation;
	next.m_restDistance = a.m_restOffset + b.m_restOffset;
	next.m_maxImpulse = btMin(a.m_maxContactImpulse, b.m_maxContactImpulse);
	next.m_torsionalPatchRadius = btMax(a.m_torsionalPatchRadius, b.m_torsionalPatchRadius);
	next.m_minTorsionalPatchRadius = btMax(a.m_minTorsionalPatchRadius, b.m_minTorsionalPatchRadius);
	next.m_offsetSlop = btMax(a.m_offsetSlop, b.m_offsetSlop);
	if (!btConstraintScalarFinite(next.m_contactDistance) || !btConstraintScalarFinite(next.m_restDistance))
		return invalid("contact distance overflow");

	next.m_input.m_step = input.m_step;
	next.m_input.m_endpoints[0] = a;
	next.m_input.m_endpoints[1] = b;
	next.m_input.m_parameters = parameters;
	next.m_input.m_maxCCDSeparation = input.m_maxCCDSeparation;
	next.m_input.m_speculativeInflation = input.m_speculativeInflation;
	next.m_input.m_hasTargetVelocity = input.m_hasTargetVelocity;
	for (int i = 0; i < input.m_points.size(); ++i)
	{
		const btPhysXContactPoint& point = input.m_points[i];
		const btScalar maxImpulse = point.m_hasMaxImpulse ? point.m_maxImpulse : next.m_maxImpulse;
		if (!nonNegative(maxImpulse)) return invalid("invalid contact impulse limit", i);
		// The native target-velocity flag belongs to the stream and survives
		// extraction even when the point that supplied the target is ignored.
		next.m_input.m_hasTargetVelocity |= !point.m_targetVelocity.isZero();
		if (maxImpulse == 0) continue;
		if (!btConstraintVectorFinite(point.m_position) || !unitNormal(point.m_normal) ||
			!btConstraintVectorFinite(point.m_targetVelocity) || !btConstraintScalarFinite(point.m_separation) ||
			!validMaterial(point.m_material))
			return invalid("invalid contact point", i);
		if (next.m_input.m_points.size() == BT_PHYSX_CONTACT_MAX_POINTS) return invalid("too many retained contact points", i);
		btPhysXContactPoint resolved = point;
		resolved.m_maxImpulse = maxImpulse;
		next.m_input.m_points.push_back(resolved);
		next.m_sourceIndices.push_back(i);
	}
	next.m_input.m_disableStrongFriction = input.m_disableStrongFriction || next.m_input.m_hasTargetVelocity;
	out = next;
	return btConstraintStatus();
}

const btAlignedObjectArray<btPhysXContactPatchState>* btPhysXContactPatchCache::previousPatches(const btPhysXContactFrame& frame) const
{
	if (!m_patches.size() || !mayReusePatches(frame) || !(frame.m_key == m_key) ||
		frame.m_input.m_step <= m_step || frame.m_input.m_step - m_step != 1)
		return 0;
	return &m_patches;
}

btConstraintStatus btPhysXContactPatchCache::commit(const btPhysXContactFrame& frame,
	const btAlignedObjectArray<btPhysXContactPatchState>& patches)
{
	if (!frame.m_input.m_step) return invalid("contact patch state requires a built frame");
	if (frame.m_input.m_step <= m_step) return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME, "stale contact patch writeback");
	if (patches.size() > BT_PHYSX_CONTACT_MAX_FRICTION_PATCHES) return invalid("too many contact friction patches");
	btAlignedObjectArray<btPhysXContactPatchState> next;
	// A target velocity disables importing anchors on that step. Fresh
	// anchors from that step can be used if the next stream permits it.
	const bool retain = frame.m_input.m_points.size() != 0;
	for (int i = 0; i < patches.size(); ++i)
	{
		const btPhysXContactPatchState& patch = patches[i];
		if (!validPatch(patch)) return invalid("invalid contact friction patch", i);
		if (retain && !patch.m_broken && patch.m_anchorCount && !(patch.m_material.m_flags & frictionDisableFlags))
			next.push_back(patch);
	}
	m_key = frame.m_key;
	m_step = frame.m_input.m_step;
	m_patches = next;
	return btConstraintStatus();
}
