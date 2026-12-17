#ifndef CONTACT_TEST_FIXTURE_H
#define CONTACT_TEST_FIXTURE_H

#include "BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h"

namespace ContactTestFixture
{
inline btPhysXContactPairInput rigidContact()
{
	btPhysXContactPairInput input;
	input.m_step = 1;
	input.m_endpoints[0].m_type = BT_PHYSX_CONTACT_DYNAMIC;
	input.m_endpoints[0].m_shape = btPhysXContactShapeRef(1, btConstraintObjectRef(11, BT_CONSTRAINT_RIGID_BODY));
	input.m_endpoints[1].m_shape = btPhysXContactShapeRef(2);
	btPhysXContactPoint point;
	point.m_material.m_flags = BT_PHYSX_CONTACT_DISABLE_FRICTION;
	input.m_points.push_back(point);
	return input;
}
}

#endif
