#include "BulletDynamics/ConstraintSolver/btSolverHooksInternal.h"
#include <cmath>

namespace btHook
{
typedef btAlignedObjectArray<btSolverBody> SiBodies;
typedef btAlignedObjectArray<btSolverConstraint> SiRows;

static bool siFinite(const btVector3& v)
{
	return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

static void siSample(btSolverRowSample& sample, const btSolverConstraint& row, const SiBodies& bodies)
{
	sample.linear[0] = row.m_contactNormal1;
	sample.linear[1] = row.m_contactNormal2;
	sample.angular[0] = row.m_relpos1CrossNormal;
	sample.angular[1] = row.m_relpos2CrossNormal;
	for (int i = 0; i < 2; ++i)
	{
		const btSolverBody& b = bodies[i ? row.m_solverBodyIdB : row.m_solverBodyIdA];
		sample.velocity[i] = b.m_linearVelocity + b.m_externalForceImpulse + b.m_deltaLinearVelocity;
		sample.spin[i] = b.m_angularVelocity + b.m_externalTorqueImpulse + b.m_deltaAngularVelocity;
		sample.deltaVelocity[i] = b.m_deltaLinearVelocity;
		sample.deltaSpin[i] = b.m_deltaAngularVelocity;
	}
	sample.impulse = btScalar(row.m_appliedImpulse);
	sample.lower = row.m_lowerLimit;
	sample.upper = row.m_upperLimit;
	sample.rhs = row.m_rhs;
	sample.cfm = row.m_cfm;
	sample.diagonal = row.m_jacDiagABInv;
	// SI folds the initial velocity into rhs. This multiplier acts on
	// the solver's projected *delta*, never the full sampled velocity.
	sample.velocityMultiplier = -row.m_jacDiagABInv;
}

static void siValidate(const btSolverConstraint& row, btScalar value)
{
	if (!std::isfinite(value) || !(value >= row.m_lowerLimit && value <= row.m_upperLimit))
		fail("SI impulse is not finite or exceeds its prepared bounds");
	if (!std::isfinite(row.m_jacDiagABInv) || row.m_jacDiagABInv < 0 ||
		(value != 0 && row.m_jacDiagABInv == 0))
		fail("SI invalid impulse response");
}

static void siApply(btSolverBody& body, const btVector3& normal, const btVector3& angular,
	btScalar offset, btScalar delta, bool scalar)
{
	if (!body.m_originalBody || delta == 0) return;
	const btVector3 linear = normal * body.internalGetInvMass();
	if (scalar)
		body.internalApplyImpulse(linear * (1 + offset), angular, delta);
	else
	{
		// The SIMD path folds the factors into the prepared response.
		body.m_deltaLinearVelocity += linear * delta;
		body.m_deltaAngularVelocity += angular * delta;
	}
	if (!siFinite(body.m_deltaLinearVelocity) || !siFinite(body.m_deltaAngularVelocity) ||
		!siFinite(body.m_linearVelocity + body.m_externalForceImpulse + body.m_deltaLinearVelocity) ||
		!siFinite(body.m_angularVelocity + body.m_externalTorqueImpulse + body.m_deltaAngularVelocity))
		fail("SI velocity overflow");
}

static void siApplyPair(const btSolverConstraint& r, btSolverBody& a, btSolverBody& b,
	btScalar delta, bool scalar)
{
	// A response offset on either side selects the scalar kernel for both.
	scalar = scalar || r.m_linearResponseOffsetA != 0 || r.m_linearResponseOffsetB != 0;
	siApply(a, r.m_contactNormal1, r.m_angularComponentA, r.m_linearResponseOffsetA, delta, scalar);
	siApply(b, r.m_contactNormal2, r.m_angularComponentB, r.m_linearResponseOffsetB, delta, scalar);
}

static void siCommit(btSolverBody& dst, const btSolverBody& src)
{
	dst.m_deltaLinearVelocity = src.m_deltaLinearVelocity;
	dst.m_deltaAngularVelocity = src.m_deltaAngularVelocity;
}

void siBegin(Run& run, SiBodies& bodies, SiRows& rows, const btContactSolverInfo& info, bool scalar)
{
	Batch& batch = run.si;
	batch.reset(BT_HOOK_SI, info.m_timeStep, false, run.mixed);
	btTypedConstraint* prev = 0;
	int source = 0;
	for (int i = 0; i < rows.size(); ++i)
	{
		const btSolverConstraint& r = rows[i];
		btTypedConstraint* owner = static_cast<btTypedConstraint*>(r.m_originalContactPoint);
		if (!owner || r.m_solverBodyIdA < 0 || r.m_solverBodyIdA >= bodies.size() ||
			r.m_solverBodyIdB < 0 || r.m_solverBodyIdB >= bodies.size())
			fail("SI unknown row owner or endpoint");
		// convertJoints emits one contiguous block per owner, before random
		// iteration order. Native joints do not store an ordinal in frictionIndex.
		if (owner != prev) source = 0;
		batch.add(owner, source++);
		prev = owner;
	}
	batch.refresh = [&batch, &bodies, &rows]() {
		for (int i = 0; i < rows.size(); ++i)
			siSample(batch.rows[i].row, rows[i], bodies);
	};
	batch.prepared();
	bool any = false;
	for (int i = 0; i < rows.size(); ++i)
	{
		const auto& edit = batch.rows[i];
		if (!edit.seeded) continue;
		if (btScalar(rows[i].m_appliedImpulse) != 0)
			fail("SI row already initialized by another provider");
		siValidate(rows[i], edit.seed);
		if (edit.seed != 0) any = true;
	}
	if (!any) return;

	// Stage against the current solver velocities, including contributions
	// from other constraints. No live impulse changes until the last check.
	SiBodies staged;
	staged.reserve(bodies.size());
	for (int i = 0; i < bodies.size(); ++i) staged.push_back(bodies[i]);
	for (int i = 0; i < rows.size(); ++i)
	{
		const auto& edit = batch.rows[i];
		if (!edit.seeded || edit.seed == 0) continue;
		const btSolverConstraint& r = rows[i];
		siApplyPair(r, staged[r.m_solverBodyIdA], staged[r.m_solverBodyIdB], edit.seed, scalar);
	}
	for (int i = 0; i < bodies.size(); ++i) siCommit(bodies[i], staged[i]);
	for (int i = 0; i < rows.size(); ++i)
		if (batch.rows[i].seeded) rows[i].m_appliedImpulse = batch.rows[i].seed;
}

static btScalar siSolve(Batch& batch, int i, btSolverConstraint& r, SiBodies& bodies, bool scalar)
{
	// An earlier row sharing the endpoint may have run since before().
	siSample(batch.rows[i].row, r, bodies);
	const btScalar next = batch.kernel(i);
	siValidate(r, next);
	const btScalar delta = next - btScalar(r.m_appliedImpulse);
	if (delta == 0) return 0;
	if (!(r.m_jacDiagABInv > 0)) fail("SI inactive kernel row");
	const btScalar residual = btScalar(delta * (1. / r.m_jacDiagABInv));
	if (!std::isfinite(residual)) fail("SI invalid residual");
	btSolverBody& a = bodies[r.m_solverBodyIdA];
	btSolverBody& b = bodies[r.m_solverBodyIdB];
	btSolverBody stagedA = a, stagedB = b;
	siApplyPair(r, stagedA, &a == &b ? stagedA : stagedB, delta, scalar);
	siCommit(a, stagedA);
	if (&a != &b) siCommit(b, stagedB);
	r.m_appliedImpulse = next;
	return residual;
}

void siFinish(Run& run)
{
	run.si.writeback();
	run.si.clear();
}
}
