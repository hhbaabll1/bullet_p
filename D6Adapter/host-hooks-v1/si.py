"""Overlay the two sequential impulse dispatch paths without changing the class layout."""
from pathlib import Path


def transform(s: str) -> str:
    def once(old, new):
        nonlocal s
        if s.count(old) != 1:
            raise ValueError("unexpected SI source around " + old[:100])
        s = s.replace(old, new)

    include = '#include "BulletDynamics/Dynamics/btRigidBody.h"\n'
    code = Path(__file__).with_name("si.inc").read_text(encoding="utf-8")
    once(include, include + code + "\n")

    first = '\tBT_PROFILE("solveSingleIteration");'
    once(first, first + """
	btHook::Run* hookRun = btHook::forSolver(this);
	if (hookRun && hookRun->si.rows.size() != size_t(m_tmpSolverNonContactConstraintPool.size()))
		btHook::fail("SI batch not prepared");
	if (hookRun) hookRun->si.before(iteration, hookRun->siPhase);""")
    last = '\treturn leastSquaresResidual;\n}'
    once(last, '\tif (hookRun) hookRun->si.after();\n' + last)
    solve = 'resolveSingleConstraintRowGeneric(m_tmpSolverBodyPool[constraint.m_solverBodyIdA], m_tmpSolverBodyPool[constraint.m_solverBodyIdB], constraint);'
    once('btScalar residual = ' + solve, """btScalar residual;
			const int poolIndex = m_orderNonContactConstraintPool[j];
			if (hookRun && hookRun->si.rows[poolIndex].custom)
			{
				residual = btHook::siSolve(hookRun->si, poolIndex, constraint, m_tmpSolverBodyPool,
					getActiveConstraintRowSolverGeneric() == getScalarConstraintRowSolverGeneric());
			}
			else
				residual = """ + solve)
    # The ordinary solver can be subclassed. Run the hook after the last setup
    # override and before the first finish override, just as in the mixed path.
    start = s.index('\n\tsolveGroupCacheFriendlySetup(', s.index('btScalar btSequentialImpulseConstraintSolver::solveGroup(')) + 1
    end = s.index('\n\treturn 0.f;', start)
    original = s[start:end]
    calls = [line for line in original.splitlines() if line.strip()]
    if len(calls) != 3 or 'solveGroupCacheFriendlyIterations(' not in calls[1] or 'solveGroupCacheFriendlyFinish(' not in calls[2]:
        raise ValueError("unexpected SI group dispatch")
    once(original, """	btHook::Run* hookRun = btHook::forSolver(this);
	const unsigned long savedSeed = hookRun ? m_btSeed2 : 0;
	try
	{
	%s
		if (hookRun)
			btHook::siBegin(*hookRun, m_tmpSolverBodyPool, m_tmpSolverNonContactConstraintPool,
				infoGlobal, getActiveConstraintRowSolverGeneric() == getScalarConstraintRowSolverGeneric());
	%s
		if (hookRun) btHook::siFinish(*hookRun);
	%s
	}
	catch (...)
	{
		if (hookRun)
		{
			// Failed setup or callback: drop transient solver state without
			// entering the normal feedback and velocity writeback path.
			for (int i = 0; i < m_tmpSolverBodyPool.size(); ++i)
				if (btRigidBody* body = m_tmpSolverBodyPool[i].m_originalBody)
					body->setCompanionId(-1);
			m_tmpSolverBodyPool.resizeNoInitialize(0);
			m_tmpSolverNonContactConstraintPool.resizeNoInitialize(0);
			m_tmpSolverContactConstraintPool.resizeNoInitialize(0);
			m_tmpSolverContactFrictionConstraintPool.resizeNoInitialize(0);
			m_tmpSolverContactRollingFrictionConstraintPool.resizeNoInitialize(0);
			m_orderNonContactConstraintPool.resizeNoInitialize(0);
			m_orderTmpConstraintPool.resizeNoInitialize(0);
			m_orderFrictionConstraintPool.resizeNoInitialize(0);
			m_tmpConstraintSizesPool.resizeNoInitialize(0);
			m_kinematicBodyUniqueIdToSolverBodyTable.resizeNoInitialize(0);
			m_fixedBodyId = -1;
			m_maxOverrideNumSolverIterations = 0;
			m_leastSquaresResidual = 0;
			m_btSeed2 = savedSeed;
			hookRun->si.clear();
		}
		throw;
	}
""" % tuple(calls))
    return s
