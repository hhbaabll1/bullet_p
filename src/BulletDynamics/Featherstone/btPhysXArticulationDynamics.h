/* Reduced-coordinate CPU dynamics queries. Bullet zlib license. */
#ifndef BT_PHYSX_ARTICULATION_DYNAMICS_H
#define BT_PHYSX_ARTICULATION_DYNAMICS_H

#include "btPhysXArticulationTgs.h"

// One object per prepared tree state. The tree must outlive the queries.
// Re-run commonInit after publishing a state, changing parameters or stepping.
class btPhysXArticulationDynamics
{
	typedef btAlignedObjectArray<btScalar> Scalars;
	typedef btAlignedObjectArray<btSpatialMotionVector> Motions;
	typedef btAlignedObjectArray<btSpatialForceVector> Forces;
	const btPhysXArticulation* m_tree = nullptr;
	uint64_t m_version = 0;
	btPhysXArticulationResponse m_response;
	btVector3 m_gravity{0,0,0}, m_center{0,0,0}, m_offset{0,0,0};
	btMatrix3x3 m_inverseInertia{btMatrix3x3::getIdentity()};
	btScalar m_inverseMass = 0;
	int m_base = 0, m_cols = 0;
	btConstraintStatus check(const btPhysXArticulationCache& cache) const;
	void column(int col, Motions& out) const;
	void project(Forces& force, Scalars& result, bool reduced) const;
	void inertia(const Motions& acceleration, Forces& into) const;
	btConstraintStatus velocityTerms(Scalars& velocity, Motions& bias, Forces& gyro, bool withCoriolis) const;
	btConstraintStatus mass(btPhysXArticulationCache& cache, bool reduced) const;
	enum Term { Gravity, Coriolis, External, Joint };
	btConstraintStatus force(btPhysXArticulationCache& cache, Term term, bool reduced) const;
public:
	BT_DECLARE_ALIGNED_ALLOCATOR();
	btConstraintStatus commonInit(const btPhysXArticulation& tree,
		const btVector3& gravity = btVector3(0,0,0), const Scalars& armature = Scalars());
	btConstraintStatus computeDenseJacobian(btPhysXArticulationCache&) const;
	btConstraintStatus computeMassMatrix(btPhysXArticulationCache&) const;
	btConstraintStatus computeGeneralizedMassMatrix(btPhysXArticulationCache&) const;
	btConstraintStatus computeGravityCompensation(btPhysXArticulationCache&) const;
	btConstraintStatus computeGeneralizedGravityForce(btPhysXArticulationCache&) const;
	btConstraintStatus computeCoriolisCompensation(btPhysXArticulationCache&) const;
	btConstraintStatus computeCoriolisAndCentrifugalForce(btPhysXArticulationCache&) const;
	btConstraintStatus computeGeneralizedExternalForce(btPhysXArticulationCache&) const;
	btConstraintStatus computeJointForce(btPhysXArticulationCache&) const;
	btConstraintStatus computeJointAcceleration(btPhysXArticulationCache&) const;
	btConstraintStatus computeArticulationCOM(btVector3& result, bool rootFrame = false) const;
	btConstraintStatus computeCentroidalMomentumMatrix(btPhysXArticulationCache&) const;
};
#endif
