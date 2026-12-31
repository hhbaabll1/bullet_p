"""Overlay the scalar and native-float 1D TGS passes in the isolated host."""
from pathlib import Path


def transform(s: str) -> str:
    def once(old, new):
        nonlocal s
        if s.count(old) != 1:
            raise ValueError("unexpected TGS source around " + old[:110])
        s = s.replace(old, new)

    before, after = Path(__file__).with_name("tgs.inc").read_text(encoding="utf-8").split("// BATCH\n")
    inc = '#include "btPhysXTgsDynamicsWorld.h"'
    once(inc, inc + '''
#include "BulletDynamics/ConstraintSolver/btSolverHooksInternal.h"
#include <memory>
#include <unordered_map>''')
    marker = "void solveNativeRow(PreparedRow& row,"
    once(marker, before + "\n" + marker)
    marker = "btConstraintStatus appendRigidRows("
    once(marker, after + "\n" + marker)
    for kind in ("float", "btScalar"):
        suffix = kind + " elapsed, bool positionIteration)" if kind == "float" else kind + " elapsed,bool positionIteration)"
        once(suffix, suffix[:-1] + ", const TgsVisit* hook=nullptr)")

    # Read-only samples keep the physical angular Jacobian alongside its
    # mass-weighted version. The scalar projection comes from the actual
    # native-float calculation, including its denominator threshold.
    once('''    if ((!activeA && !activeB) || (row.source.m_spring && !positionIteration))
        return;''', '''    const bool skip=(!activeA && !activeB) || (row.source.m_spring && !positionIteration);
    if (skip && (!hook || hook->op!=TgsInspect))
    {
        if (hook && hook->op==TgsSeed) btHook::fail("inactive native TGS seed");
        return;
    }''')
    marker = '    FloatV basisError = FZero();'
    once(marker, '''    Vec3V worldA=V3Zero(), worldB=V3Zero();
    if (hook)
    {
        worldA=V3Add(V3LoadU(vector(row.angularOffsetA)),V3Cross(ra,linearA));
        worldB=V3Add(V3LoadU(vector(row.angularOffsetB)),V3Cross(rb,linearB));
    }
''' + marker)
    marker = '            angularB = V3Sub(angularB, V3Scale(bx, projection));'
    once(marker, marker + '''
            if (hook)
            {
                worldA=V3Sub(worldA,V3Scale(V3LoadU(vector(basis.source.m_angularA)),projection));
                worldB=V3Sub(worldB,V3Scale(V3LoadU(vector(basis.source.m_angularB)),projection));
            }''')
    marker = '    const FloatV next = FClamp(FAdd(old, FScaleAdd(velocityMultiplier, speed, constant)),'
    once(marker, '''    FloatV next;
    if (hook)
    {
        float responseValue,rhsValue,multiplier;
        FStore(unit,&responseValue);
        FStore(constant,&rhsValue);
        FStore(velocityMultiplier,&multiplier);
        PxVec3 wa,wb;
        V3StoreU(worldA,wa);
        V3StoreU(worldB,wb);
        hook->sample(row,a,b,vector(wa),vector(wb),true,responseValue,rhsValue,multiplier,skip);
        if (hook->op==TgsInspect) return;
        next=FLoad(float(hook->requested(responseValue)));
    }
    else next = FClamp(FAdd(old, FScaleAdd(velocityMultiplier, speed, constant)),''')
    once('    if (row.reportResiduals)\n', '    if (row.reportResiduals && (!hook || hook->op!=TgsSeed))\n')
    marker='        V3StoreU(V3ScaleAdd(angularB, FMul(impulse, scaleB), V3LoadU(y.angular)), b.native.angular);\n    }'
    once(marker, marker + '''
    if (hook && (!x.linear.isFinite() || !y.linear.isFinite() || !x.angular.isFinite() || !y.angular.isFinite()))
        btHook::fail("nonfinite native TGS response");''')

    once('    if(!(isDynamic(a)&&a.body->isActive())&&!(isDynamic(b)&&b.body->isActive()))return;',
         '''    const bool inactive=!(isDynamic(a)&&a.body->isActive())&&!(isDynamic(b)&&b.body->isActive());
    if (inactive && (!hook || hook->op!=TgsInspect))
    {
        if (hook && hook->op==TgsSeed) btHook::fail("inactive scalar TGS seed");
        return;
    }''')
    once('    if(unit<=0&&!s.m_spring){ if(r.reportResiduals) r.recordResidual(positionIteration,0,0); return; }',
         '''    if (unit<=0 && !s.m_spring)
    {
        if (hook)
        {
            if (hook->op!=TgsInspect) btHook::fail("zero scalar TGS response");
            hook->sample(r,a,b,aa,ab,false,unit,0,0,true);
        }
        else if(r.reportResiduals) r.recordResidual(positionIteration,0,0);
        return;
    }''')
    once('    const btScalar next=btClamped(r.impulse+update,s.m_minImpulse,s.m_maxImpulse);',
         '''    btScalar next;
    if (hook)
    {
        const bool skip=inactive || (s.m_spring && !positionIteration);
        const btScalar scale=s.m_spring?btScalar(1):btScalar(1)/unit;
        hook->sample(r,a,b,aa,ab,false,unit,(bias+r.targetVelocity)*scale,r.velocityMultiplier*scale,skip);
        if (hook->op==TgsInspect || skip) return;
        next=hook->requested(unit);
    }
    else next=btClamped(r.impulse+update,s.m_minImpulse,s.m_maxImpulse);''')
    once('    if(r.reportResiduals) r.recordResidual(positionIteration,delta,',
         '    if(r.reportResiduals && (!hook || hook->op!=TgsSeed)) r.recordResidual(positionIteration,delta,')
    marker='    apply(b,s.m_linearB,ab,r.linearScaleB,r.angularScaleB,delta);'
    once(marker, marker + '''
    if (hook && (!btConstraintVectorFinite(a.body->getLinearVelocity()) ||
                 !btConstraintVectorFinite(b.body->getLinearVelocity()) ||
                 !btConstraintVectorFinite(a.body->getAngularVelocity()) ||
                 !btConstraintVectorFinite(b.body->getAngularVelocity())))
        btHook::fail("nonfinite scalar TGS response");''')

    # The non-CPU path has a second constant pass after force prediction.
    # The CPU path also needs solver velocity limiting before any seed.
    marker='    const int bulletIterations=bullet.iterationCount(getSolverInfo());'
    once(marker, '''    const bool tgsHooks=btHook::forWorld(this) && rows.size();
    std::vector<std::unique_ptr<TgsBatch>> cpuWatches;
    TgsBatch* tgsWatch=nullptr;
    if (tgsHooks && !cpu.enabled())
    {
        cpuWatches.emplace_back(new TgsBatch(rows,bodies,0,rows.size(),dt,m_nativeFloatArithmetic));
        tgsWatch=cpuWatches.front().get();
        seedTgsBatches(cpuWatches,bullet.pool(),m_nativeFloatArithmetic);
    }
''' + marker)
    marker='        m_contactRouting.seedSolverVelocities(pool);'
    once(marker,marker+'''
        if (tgsHooks)
        {
            cpuWatches.resize(owners.size());
            for (int i=0;i<owners.size();++i)
                if (offsets[i]!=offsets[i+1])
                    cpuWatches[i].reset(new TgsBatch(rows,bodies,offsets[i],offsets[i+1],dt,m_nativeFloatArithmetic,&pool));
            seedTgsBatches(cpuWatches,pool,m_nativeFloatArithmetic);
        }''')
    marker='                const bool position=local.isPositionIteration(it);'
    once(marker,marker+'''
                TgsBatch* localWatch=tgsHooks?cpuWatches[id].get():nullptr;
                if (localWatch)
                    localWatch->before(it,position,m_nativeFloatArithmetic?btScalar(elapsed[id]):local.elapsedPositionTime(it));''')
    marker='                    if (m_nativeFloatArithmetic) solveNativeRow(rows[i],rows,bodies,elapsed[id],position);'
    once(marker,'''                    if (localWatch) localWatch->visit(i,TgsCustom);
                    else if (m_nativeFloatArithmetic) solveNativeRow(rows[i],rows,bodies,elapsed[id],position);''')
    marker='                if (position) elapsed[id]+=nativeDt/float(local.m_positions);'
    once(marker,'                if (localWatch) localWatch->batch.after();\n'+marker)

    marker='            const btScalar elapsed=step.elapsedPositionTime(iteration);'
    once(marker, marker+'''
            if (tgsWatch) tgsWatch->before(iteration,position,m_nativeFloatArithmetic?btScalar(nativeElapsed):elapsed);''')
    marker='                    solveNativeRow(rows[solveOrder[i]], rows, bodies, nativeElapsed, position);'
    once(marker,'''                    if (tgsWatch) tgsWatch->visit(solveOrder[i],TgsCustom);
                    else solveNativeRow(rows[solveOrder[i]], rows, bodies, nativeElapsed, position);''')
    marker='                    solveRow(rows[solveOrder[i]],rows,bodies,elapsed,position);'
    once(marker,'''                    if (tgsWatch) tgsWatch->visit(solveOrder[i],TgsCustom);
                    else solveRow(rows[solveOrder[i]],rows,bodies,elapsed,position);
            if (tgsWatch) tgsWatch->batch.after();''')
    marker='    bullet.finish(collisionBodies,getSolverInfo());'
    once(marker,'''    if (m_tgsStatus.isOk())
        for (const auto& observer:cpuWatches) if (observer)
        {
            if (cpu.enabled()) observer->published=&bullet.pool();
            observer->batch.writeback();
        }
''' + marker)
    return s
