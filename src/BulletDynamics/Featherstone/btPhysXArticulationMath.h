/* Shared CPU articulation spatial algebra. Bullet zlib license. */
#ifndef BT_PHYSX_ARTICULATION_MATH_H
#define BT_PHYSX_ARTICULATION_MATH_H
#include "btPhysXArticulation.h"

namespace btPhysXArticulationMath
{
inline btMatrix3x3 diagonal(const btVector3& v)
{
	return btMatrix3x3(v.x(), 0, 0, 0, v.y(), 0, 0, 0, v.z());
}

inline btMatrix3x3 worldInertia(const btPhysXArticulationLinkDesc& link, const btTransform& comPose)
{
	const btMatrix3x3& basis = comPose.getBasis();
	return basis.scaled(link.m_inertia) * basis.transpose();
}

inline bool finiteMatrix(const btMatrix3x3& matrix)
{
	return btConstraintVectorFinite(matrix[0]) && btConstraintVectorFinite(matrix[1]) && btConstraintVectorFinite(matrix[2]);
}

inline bool invertInertia(const btMatrix3x3& matrix, btMatrix3x3& inverse)
{
	const btScalar scale = btMax(matrix[0][0], btMax(matrix[1][1], matrix[2][2]));
	if (!(scale > 0) || !btConstraintScalarFinite(scale)) return false;
	const btMatrix3x3 scaled = matrix * (btScalar(1) / scale);
	const btScalar determinant = scaled.determinant();
	if (!(determinant > 0) || !btConstraintScalarFinite(determinant)) return false;
	inverse = scaled.inverse() * (btScalar(1) / scale);
	return finiteMatrix(inverse);
}

template <typename Vector>
bool finiteSpatial(const Vector& v)
{
	return btConstraintVectorFinite(v.getAngular()) && btConstraintVectorFinite(v.getLinear());
}

struct Momentum
{
	btVector3 m_center, m_linear, m_angular;
	btMatrix3x3 m_inertia;
	btScalar m_inverseMass;
};

inline Momentum measureMomentum(const btPhysXArticulation& tree, const btAlignedObjectArray<btPhysXArticulationLinkState>& geometry,
	const btAlignedObjectArray<btSpatialMotionVector>& velocities)
{
	Momentum result;
	result.m_center.setZero();
	result.m_linear.setZero();
	result.m_angular.setZero();
	result.m_inertia = diagonal(btVector3(0, 0, 0));
	btScalar massSum = 0;
	for (int i = 0; i < geometry.size(); ++i)
	{
		const btScalar mass = tree.getLink(i)->m_mass;
		massSum += mass;
		result.m_center += geometry[i].m_comWorld.getOrigin() * mass;
		if (velocities.size()) result.m_linear += velocities[i].getLinear() * mass;
	}
	result.m_inverseMass = btScalar(1) / massSum;
	result.m_center *= result.m_inverseMass;
	const btVector3 comVelocity = result.m_linear * result.m_inverseMass;
	for (int i = 0; i < geometry.size(); ++i)
	{
		const btPhysXArticulationLinkDesc& link = *tree.getLink(i);
		const btVector3 offset = geometry[i].m_comWorld.getOrigin() - result.m_center;
		const btMatrix3x3 inertia = worldInertia(link, geometry[i].m_comWorld);
		if (velocities.size()) result.m_angular += inertia * velocities[i].getAngular() +
			(offset * link.m_mass).cross(velocities[i].getLinear() - comVelocity);
		const btScalar squaredDistance = offset.length2();
		result.m_inertia += inertia +
			(diagonal(btVector3(squaredDistance, squaredDistance, squaredDistance)) - btSpatialOuterProduct(offset, offset)) * link.m_mass;
	}
	return result;
}

inline btSpatialMotionVector jointBias(const btVector3& parentOmega, const btVector3& offset,
	const btSpatialMotionVector& relative)
{
	return btSpatialMotionVector(parentOmega.cross(relative.getAngular()),
		parentOmega.cross(parentOmega.cross(offset)) + 2 * parentOmega.cross(relative.getLinear()) +
		relative.getAngular().cross(relative.getLinear()));
}
}
#endif
