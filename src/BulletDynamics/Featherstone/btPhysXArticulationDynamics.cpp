/* PhysX 5.6.1 CPU articulation cache queries. Bullet zlib license.
   Reference: DyFeatherstone{Articulation,InverseDynamic,ForwardDynamic}.cpp. */
#include "btPhysXArticulationDynamics.h"
#include "btPhysXArticulationMath.h"

namespace
{
using namespace btPhysXArticulationMath;
btConstraintStatus invalid(const char* text, int i=-1)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,text,i);
}
btConstraintStatus stale()
{
	return btConstraintStatus(BT_CONSTRAINT_STALE_FRAME,"call commonInit for the current articulation state");
}
bool valid(const btAlignedObjectArray<btScalar>& a)
{
	for (int i=0; i<a.size(); ++i) if (!btConstraintScalarFinite(a[i])) return false;
	return true;
}
}

btConstraintStatus btPhysXArticulationDynamics::commonInit(const btPhysXArticulation& tree,
	const btVector3& gravity, const Scalars& armature)
{
	if (!tree.getLinkCount() || !btConstraintVectorFinite(gravity)) return invalid("empty tree or invalid gravity");
	btPhysXArticulationDynamics next;
	const auto status = next.m_response.prepare(tree,armature);
	if (!status.isOk()) return status;
	const Momentum locked = measureMomentum(tree,tree.m_linkStates,Motions());
	if (!btConstraintVectorFinite(locked.m_center) || !(locked.m_inverseMass>0) ||
		(!tree.hasFixedBase() && !invertInertia(locked.m_inertia,next.m_inverseInertia)))
		return invalid("invalid composite inertia");
	next.m_center = locked.m_center;
	next.m_offset = locked.m_center-tree.getLinkState(0)->m_comWorld.getOrigin();
	next.m_inverseMass = locked.m_inverseMass;
	next.m_tree = &tree;
	next.m_version = tree.m_stateVersion;
	next.m_gravity = gravity;
	next.m_base = tree.hasFixedBase() ? 0 : 6;
	next.m_cols = next.m_base + tree.getDofCount();
	*this = next;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationDynamics::check(const btPhysXArticulationCache& c) const
{
	if (!m_tree || m_tree->m_stateVersion!=m_version) return stale();
	return m_tree->checkCache(c);
}

btConstraintStatus btPhysXArticulationDynamics::computeArticulationCOM(btVector3& out, bool rootFrame) const
{
	if (!m_tree || m_tree->m_stateVersion!=m_version) return stale();
	out = rootFrame ? m_tree->getLinkState(0)->m_comWorld.invXform(m_center) : m_center;
	return btConstraintStatus();
}

void btPhysXArticulationDynamics::column(int col, Motions& out) const
{
	const auto& factors = m_response.m_links;
	out.resize(factors.size());
	out[0].setZero();
	if (col<m_base)
	{
		btVector3 axis(0,0,0);
		axis[col%3]=1;
		if (col<3) out[0].setLinear(axis);
		else out[0].setAngular(axis);
	}
	for (int i=1; i<factors.size(); ++i)
	{
		const auto& f = factors[i];
		f.m_fromParent.transform(out[f.m_parent],out[i]);
		const int d = col-m_base-f.m_dofOffset;
		if (d>=0 && d<f.m_dofCount) out[i] += f.m_motion[d];
	}
}

btConstraintStatus btPhysXArticulationDynamics::computeDenseJacobian(btPhysXArticulationCache& c) const
{
	const auto status = check(c);
	if (!status.isOk()) return status;
	const int skip = m_base ? 0 : 1;
	Scalars jacobian;
	jacobian.resize(c.m_denseJacobian.size());
	Motions motion;
	for (int col=0; col<m_cols; ++col)
	{
		column(col,motion);
		for (int i=skip; i<motion.size(); ++i)
			for (int k=0; k<6; ++k)
				jacobian[(6*(i-skip)+k)*m_cols+col] = k<3 ? motion[i].getLinear()[k] : motion[i].getAngular()[k-3];
	}
	if (!valid(jacobian)) return invalid("Jacobian overflow");
	c.m_denseJacobian = jacobian;
	c.m_jacobianRows = 6*(m_tree->getLinkCount()-skip);
	c.m_jacobianCols = m_cols;
	return btConstraintStatus();
}

void btPhysXArticulationDynamics::inertia(const Motions& acceleration, Forces& into) const
{
	for (int i=0; i<acceleration.size(); ++i)
	{
		const auto& link = *m_tree->getLink(i);
		into[i].addLinear(acceleration[i].getLinear()*link.m_mass);
		into[i].addAngular(worldInertia(link,m_tree->getLinkState(i)->m_comWorld)*acceleration[i].getAngular());
	}
}

void btPhysXArticulationDynamics::project(Forces& force, Scalars& result, bool reduced) const
{
	// Older joint-only APIs eliminate the free root, not just its six
	// output rows. Solve the composite root wrench about the system COM.
	const auto& factors = m_response.m_links;
	if (reduced && m_base)
	{
		btVector3 linear(0,0,0), angular(0,0,0);
		for (int i=0; i<force.size(); ++i)
		{
			const auto r = m_tree->getLinkState(i)->m_comWorld.getOrigin()-m_center;
			linear += force[i].getLinear();
			angular += force[i].getAngular()+r.cross(force[i].getLinear());
		}
		const btVector3 alpha = m_inverseInertia*angular;
		for (int i=0; i<force.size(); ++i)
		{
			const auto& link = *m_tree->getLink(i);
			const auto& com = m_tree->getLinkState(i)->m_comWorld;
			force[i].addLinear(-(linear*m_inverseMass+alpha.cross(com.getOrigin()-m_center))*link.m_mass);
			force[i].addAngular(-(worldInertia(link,com)*alpha));
		}
	}
	const int base = reduced ? 0 : m_base;
	result.resize(base+m_tree->getDofCount());
	for (int i=force.size()-1; i>0; --i)
	{
		const auto& f = factors[i];
		for (int d=0; d<f.m_dofCount; ++d)
			result[base+f.m_dofOffset+d] = f.m_motion[d].dot(force[i]);
		f.m_fromParent.transformInverse(force[i],force[f.m_parent],btSpatialTransformationMatrix::Add);
	}
	if (base)
		for (int k=0; k<3; ++k)
		{
			result[k] = force[0].getLinear()[k];
			result[k+3] = force[0].getAngular()[k];
		}
}

btConstraintStatus btPhysXArticulationDynamics::mass(btPhysXArticulationCache& c, bool reduced) const
{
	const auto status = check(c);
	if (!status.isOk()) return status;
	const int size = reduced ? m_tree->getDofCount() : m_cols;
	Scalars matrix, projected;
	matrix.resize(size*size);
	Motions motion;
	Forces loads;
	// Each unit acceleration uses one outward and one inward tree pass.
	// CRB queries exclude joint armature. ABA response includes it.
	for (int j=0; j<size; ++j)
	{
		column(j + (reduced ? m_base : 0),motion);
		loads.resize(0);
		loads.resize(motion.size());
		inertia(motion,loads);
		project(loads,projected,reduced);
		for (int i=0; i<=j; ++i) matrix[i*size+j] = matrix[j*size+i] = projected[i];
	}
	if (!valid(matrix)) return invalid("mass matrix overflow");
	c.m_massMatrix = matrix;
	c.m_massMatrixSize = size;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationDynamics::velocityTerms(Scalars& velocity, Motions& bias,
	Forces& gyro, bool withCoriolis) const
{
	if (!valid(velocity)) return invalid("nonfinite joint velocity");
	m_tree->clampJointVelocities(velocity);
	const auto& factors = m_response.m_links;
	Motions motion;
	motion.resize(factors.size());
	bias.resize(factors.size());
	gyro.resize(factors.size());
	const auto& state = m_tree->getState();
	if (m_base) motion[0].setVector(state.m_rootAngularVelocity,state.m_rootLinearVelocity);
	for (int i=0; i<factors.size(); ++i)
	{
		if (i)
		{
			const auto& f = factors[i];
			const auto& parent = motion[f.m_parent];
			f.m_fromParent.transform(parent,motion[i]);
			const auto v = f.jointMotion(velocity);
			motion[i] += v;
			if (withCoriolis) bias[i] = jointBias(parent.getAngular(),f.m_fromParent.m_trnVec,v);
		}
		const auto& w = motion[i].getAngular();
		const auto I = worldInertia(*m_tree->getLink(i),m_tree->getLinkState(i)->m_comWorld);
		gyro[i].setAngular(w.cross(I*w));
		if (!finiteSpatial(gyro[i]) || !finiteSpatial(bias[i])) return invalid("velocity bias overflow",i);
	}
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationDynamics::force(btPhysXArticulationCache& c, Term term, bool reduced) const
{
	auto status = check(c);
	if (!status.isOk()) return status;
	const int n = m_tree->getLinkCount(), d = m_tree->getDofCount();
	const auto& factors = m_response.m_links;
	Scalars velocity, result;
	Forces loads;
	Motions bias;
	if (term==Coriolis) velocity = c.m_jointVelocity;
	else velocity.resize(d,btScalar(0));
	if (term==Gravity && (!reduced || !m_base)) loads.resize(n);
	else
	{
		status = velocityTerms(velocity,bias,loads,term==Coriolis);
		if (!status.isOk()) return status;
	}
	if (term==Gravity)
	{
		for (int i=0; i<n; ++i)
		{
			// The 5.6.1 fast path uses all link masses. The old floating
			// query passes negated gravity through the inverse dynamics path.
			if (reduced && m_base && m_tree->m_runtime.enabled() && m_tree->m_runtime.m_motion[i].m_disableGravity) continue;
			loads[i].addLinear(m_gravity * (m_tree->getLink(i)->m_mass * (reduced && m_base ? 1 : -1)));
		}
	}
	else if (term==External)
	{
		for (int i=0; i<n; ++i)
		{
			if (!finiteSpatial(c.m_externalForces[i])) return invalid("invalid external wrench",i);
			loads[i] -= c.m_externalForces[i];
		}
	}
	else
	{
		if (term==Joint && !valid(c.m_jointAcceleration)) return invalid("invalid joint acceleration");
		for (int i=1; i<n; ++i)
		{
			const auto& f = factors[i];
			// Transform only the parent acceleration. The child's own
			// angular bias must not contribute another translation term.
			btSpatialMotionVector parent;
			f.m_fromParent.transform(bias[f.m_parent],parent);
			bias[i] += parent;
			if (term==Joint) bias[i] += f.jointMotion(c.m_jointAcceleration);
		}
		inertia(bias,loads);
	}
	project(loads,result,reduced);
	if (!valid(result)) return invalid("generalized force overflow");
	if (term==Coriolis) c.m_jointVelocity = velocity;
	if (reduced) c.m_jointForce = result;
	else if (term==Gravity) c.m_gravityCompensationForce = result;
	else c.m_coriolisForce = result;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationDynamics::computeJointAcceleration(btPhysXArticulationCache& c) const
{
	auto status = check(c);
	if (!status.isOk()) return status;
	Scalars velocity = c.m_jointVelocity;
	Motions bias;
	Forces rhs;
	status = velocityTerms(velocity,bias,rhs,true);
	if (!status.isOk()) return status;
	for (int i=0; i<rhs.size(); ++i)
	{
		rhs[i].setAngular(-rhs[i].getAngular());
		if (!m_tree->m_runtime.enabled() || !m_tree->m_runtime.m_motion[i].m_disableGravity)
			rhs[i].setLinear(m_gravity*m_tree->getLink(i)->m_mass);
	}
	btPhysXArticulationVelocityDelta acceleration;
	status = m_response.solve(rhs,c.m_jointForce,&bias,acceleration);
	if (!status.isOk()) return status;
	c.m_jointVelocity = velocity;
	c.m_jointAcceleration = acceleration.m_joints;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationDynamics::computeCentroidalMomentumMatrix(btPhysXArticulationCache& c) const
{
	auto status = check(c);
	if (!status.isOk()) return status;
	if (!m_base) return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"centroidal momentum requires a floating root");
	// Recompute the full matrices together so an earlier reduced query or a
	// changed velocity cannot contaminate the centroidal result.
	btPhysXArticulationCache work = c;
	status = computeMassMatrix(work);
	if (status.isOk()) status = computeCoriolisCompensation(work);
	if (!status.isOk()) return status;
	for (int col=0; col<=m_cols; ++col)
	{
		const bool bias = col==m_cols;
		const auto& input = bias ? work.m_coriolisForce : work.m_massMatrix;
		auto& output = bias ? work.m_centroidalMomentumBias : work.m_centroidalMomentumMatrix;
		const int start = bias ? 0 : col, stride = bias ? 1 : m_cols;
		const btVector3 force(input[start],input[start+stride],input[start+stride*2]);
		const auto moment = m_offset.cross(force);
		for (int k=0; k<6; ++k)
			output[start+k*stride] = input[start+k*stride] - (k<3 ? 0 : moment[k-3]);
	}
	if (!valid(work.m_centroidalMomentumMatrix) || !valid(work.m_centroidalMomentumBias))
		return invalid("centroidal momentum overflow");
	c = work;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulationDynamics::computeMassMatrix(btPhysXArticulationCache& c) const
{
	return mass(c,false);
}
btConstraintStatus btPhysXArticulationDynamics::computeGeneralizedMassMatrix(btPhysXArticulationCache& c) const
{
	return mass(c,true);
}
btConstraintStatus btPhysXArticulationDynamics::computeGravityCompensation(btPhysXArticulationCache& c) const
{
	return force(c,Gravity,false);
}
btConstraintStatus btPhysXArticulationDynamics::computeGeneralizedGravityForce(btPhysXArticulationCache& c) const
{
	return force(c,Gravity,true);
}
btConstraintStatus btPhysXArticulationDynamics::computeCoriolisCompensation(btPhysXArticulationCache& c) const
{
	return force(c,Coriolis,false);
}
btConstraintStatus btPhysXArticulationDynamics::computeCoriolisAndCentrifugalForce(btPhysXArticulationCache& c) const
{
	return force(c,Coriolis,true);
}
btConstraintStatus btPhysXArticulationDynamics::computeGeneralizedExternalForce(btPhysXArticulationCache& c) const
{
	return force(c,External,true);
}
btConstraintStatus btPhysXArticulationDynamics::computeJointForce(btPhysXArticulationCache& c) const
{
	return force(c,Joint,true);
}
