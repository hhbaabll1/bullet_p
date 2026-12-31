"""Overlay the existing hook-enabled rigid TGS translation unit.
No alternate iteration loop. The backend owns all limits, speeds and impulses.
"""


def transform(s: str) -> str:
    def replace(before, after):
        nonlocal s
        if s.count(before) != 1:
            raise ValueError(("TGS backend overlay", before[:96], s.count(before)))
        s = s.replace(before, after)

    def append(marker, body):
        replace(marker, marker + body)

    append('#include "btPhysXTgsDynamicsWorld.h"',
           '\n#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>')
    append('struct PreparedRow : btPhysXTgsRowConstants\n{', '''
    // Lifetime: the owning typed constraint's latched substep.
    btPrepared1D* projection = nullptr;''')
    append('    const int first=rows.size();', '''
    auto* extension=dynamic_cast<btBackendPreparation*>(owner);''')
    append('        r.source=source.m_rows[j];', '''
        if(extension) r.projection=extension->prepared1D(j);''')
    append('        r.initialRB=(r.source.m_hasAnchors?r.source.m_anchorB:source.m_anchorB)-bodies[b].initial.getOrigin();', '''
        if(auto* p=r.projection)
        {
            p->ready=false;
            if(!r.disablePreprocessing)
                return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"projected rows require a fixed basis",j);
            for(int k=0;k<2;++k)
                if(!btConstraintVectorFinite(p->arm[k]) || !btConstraintVectorFinite(p->correction[k]) ||
                   !btConstraintVectorFinite(p->locked[k]) || !btConstraintVectorFinite(p->spin[k]))
                    return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"nonfinite projection geometry",j);
            r.initialRA=p->arm[0];
            r.initialRB=p->arm[1];
        }''')

    replace('''    return btPreparePhysXTgsConstants(r, s, dt, h, lengthScale, erp, unit,
        r.minResponseThreshold, dynamicSpeed, kinematicSpeed, false, nativeFloatArithmetic);''',
            '''    if(!btPreparePhysXTgsConstants(r, s, dt, h, lengthScale, erp, unit,
        r.minResponseThreshold, dynamicSpeed, kinematicSpeed, false, nativeFloatArithmetic)) return false;
    if(auto* p=r.projection)
    {
        // The non-island path prepares again after predicting forces. Publish
        // the last successful setup, including its actual local position dt.
        p->dt=dt; p->h=h; p->response=unit;
        p->initialSpeed=dynamicSpeed; p->kinematicSpeed=kinematicSpeed;
        p->targetVelocity=r.targetVelocity; p->initialBias=r.initialBias;
        p->biasScale=r.biasScale; p->maxBias=r.maxBias; p->velocityMultiplier=r.velocityMultiplier;
        p->lower=nativeFloatArithmetic?btScalar(float(s.m_minImpulse)):s.m_minImpulse;
        p->upper=nativeFloatArithmetic?btScalar(float(s.m_maxImpulse)):s.m_maxImpulse;
        p->inverseDiagonal=unit>0?btScalar(1)/unit:btScalar(0);
        p->cfm=0;
        // Equivalent constants at t=0, not a prediction of later geometry.
        const btScalar scale=s.m_spring?btScalar(1):p->inverseDiagonal;
        const btScalar bias=btClamped(r.initialBias,(s.m_solveHint&1)?-SIMD_INFINITY:-r.maxBias,r.maxBias);
        p->positionRhs=(bias+r.targetVelocity)*scale;
        p->velocityRhs=s.m_spring?btScalar(0):(s.m_keepBias?p->positionRhs:r.targetVelocity*scale);
        p->positionCount=p->velocityCount=0;
        p->lastPositionRhs=p->lastVelocityRhs=0;
        p->positionImpulse=p->velocityImpulse=0;
        p->ready=true;
    }
    return true;''')

    # Keep the raw active angular Jacobian at t=0. Only the arm deltas
    # evolve; projected spin stays fixed in the original world-space basis.
    replace('''    Vec3V angularA = M33MulV3(invA, V3Mul(angularMaskA, V3Add(V3LoadU(vector(row.angularOffsetA)), V3Cross(ra, linearA))));
    Vec3V angularB = M33MulV3(invB, V3Mul(angularMaskB, V3Add(V3LoadU(vector(row.angularOffsetB)), V3Cross(rb, linearB))));''',
            '''    Vec3V worldA,worldB;
    FloatV extraMotion=FZero();
    if(const auto* p=row.projection)
    {
        const Vec3V da=V3LoadU(vector(p->correction[0])), db=V3LoadU(vector(p->correction[1]));
        const Vec3V qa=V3LoadU(vector(p->locked[0])), qb=V3LoadU(vector(p->locked[1]));
        const Vec3V ca=V3Sub(QuatRotate(QuatVLoadU(&x.deltaRotation.x),da),da);
        const Vec3V cb=V3Sub(QuatRotate(QuatVLoadU(&y.deltaRotation.x),db),db);
        worldA=V3Add(V3LoadU(vector(source.m_angularA)),V3Add(V3Cross(V3Sub(ra,initialA),linearA),V3Cross(ca,qa)));
        worldB=V3Add(V3LoadU(vector(source.m_angularB)),V3Add(V3Cross(V3Sub(rb,initialB),linearB),V3Cross(cb,qb)));
        if(positionIteration || source.m_keepBias)
        {
            // Native deltaAngular is integrated in inertia-normalized space.
            const Vec3V ka=M33MulV3(invA,V3Mul(angularMaskA,V3LoadU(vector(p->spin[0]))));
            const Vec3V kb=M33MulV3(invB,V3Mul(angularMaskB,V3LoadU(vector(p->spin[1]))));
            extraMotion=FAdd(FAdd(V3Dot(ca,qa),V3Dot(cb,qb)),
                             FAdd(V3Dot(ka,V3LoadU(x.deltaAngular)),V3Dot(kb,V3LoadU(y.deltaAngular))));
        }
    }
    else
    {
        worldA=V3Add(V3LoadU(vector(row.angularOffsetA)),V3Cross(ra,linearA));
        worldB=V3Add(V3LoadU(vector(row.angularOffsetB)),V3Cross(rb,linearB));
    }
    Vec3V angularA = M33MulV3(invA,V3Mul(angularMaskA,worldA));
    Vec3V angularB = M33MulV3(invB,V3Mul(angularMaskB,worldB));''')
    # The native hook must observe the same world Jacobians as the kernel.
    replace('''    Vec3V worldA=V3Zero(), worldB=V3Zero();
    if (hook)
    {
        worldA=V3Add(V3LoadU(vector(row.angularOffsetA)),V3Cross(ra,linearA));
        worldB=V3Add(V3LoadU(vector(row.angularOffsetB)),V3Cross(rb,linearB));
    }
''', '')
    replace('        if (source.m_angular)\n            motion = FAdd(motion,',
            '''        if (row.projection)
            motion = FAdd(motion,extraMotion);
        else if (source.m_angular)
            motion = FAdd(motion,''')
    append('    const FloatV constant = FMul(scale, FAdd(bias, target));', '''
    if(row.projection && (!hook || hook->op==TgsCustom))
    {
        float rhs;
        FStore(constant,&rhs);
        auto& p=*row.projection;
        if(positionIteration) { ++p.positionCount; p.lastPositionRhs=rhs; }
        else { ++p.velocityCount; p.lastVelocityRhs=rhs; }
    }''')
    append('    row.impulse = applied;', '''
    if(row.projection && (!hook || hook->op==TgsCustom))
    {
        if(positionIteration) row.projection->positionImpulse=applied;
        else row.projection->velocityImpulse=applied;
    }''')

    replace('''    const btVector3 ra=a.body->getCenterOfMassTransform().getBasis()*
        (a.initial.getBasis().transpose()*r.initialRA);
    const btVector3 rb=b.body->getCenterOfMassTransform().getBasis()*
        (b.initial.getBasis().transpose()*r.initialRB);
    btVector3 aa=r.angularOffsetA+ra.cross(s.m_linearA);
    btVector3 ab=r.angularOffsetB+rb.cross(s.m_linearB);''',
            '''    btVector3 aa,ab,ra,rb;
    btScalar projectedMotion=0;
    if(const auto* p=r.projection)
    {
        // D=(R(t)-R(0)) R(0)^t gives exactly zero at the initial pose.
        const auto delta=[](const BodyState& b){
            const auto& base=b.initial.getBasis();
            return (b.body->getCenterOfMassTransform().getBasis()-base)*base.transpose();
        };
        const btMatrix3x3 da=delta(a),db=delta(b);
        ra=da*r.initialRA; rb=db*r.initialRB;
        const btVector3 ca=da*p->correction[0],cb=db*p->correction[1];
        aa=s.m_angularA+ra.cross(s.m_linearA)+ca.cross(p->locked[0]);
        ab=s.m_angularB+rb.cross(s.m_linearB)+cb.cross(p->locked[1]);
        if(positionIteration || s.m_keepBias)
            projectedMotion=s.m_linearA.dot(a.deltaLinear+ra)+s.m_linearB.dot(b.deltaLinear+rb)+
                ca.dot(p->locked[0])+cb.dot(p->locked[1])+
                p->spin[0].dot(a.deltaAngular)+p->spin[1].dot(b.deltaAngular);
    }
    else
    {
        ra=a.body->getCenterOfMassTransform().getBasis()*(a.initial.getBasis().transpose()*r.initialRA);
        rb=b.body->getCenterOfMassTransform().getBasis()*(b.initial.getBasis().transpose()*r.initialRB);
        aa=r.angularOffsetA+ra.cross(s.m_linearA);
        ab=r.angularOffsetB+rb.cross(s.m_linearB);
    }''')
    replace('''        btScalar motion=s.m_linearA.dot(a.deltaLinear+ra-r.initialRA)+
            s.m_linearB.dot(b.deltaLinear+rb-r.initialRB);
        if(s.m_angular)motion+=aa.dot(a.deltaAngular)+ab.dot(b.deltaAngular);''',
            '''        btScalar motion=projectedMotion;
        if(!r.projection)
        {
            motion=s.m_linearA.dot(a.deltaLinear+ra-r.initialRA)+s.m_linearB.dot(b.deltaLinear+rb-r.initialRB);
            if(s.m_angular)motion+=aa.dot(a.deltaAngular)+ab.dot(b.deltaAngular);
        }''')
    append('    const btScalar speed=projectedVelocity(a,s.m_linearA,aa)+\n        projectedVelocity(b,s.m_linearB,ab);', '''
    if(r.projection && (!hook || hook->op==TgsCustom) && (positionIteration || !s.m_spring))
    {
        auto& p=*r.projection;
        const btScalar rhs=(bias+r.targetVelocity)*(s.m_spring?btScalar(1):btScalar(1)/unit);
        if(positionIteration) { ++p.positionCount; p.lastPositionRhs=rhs; }
        else { ++p.velocityCount; p.lastVelocityRhs=rhs; }
    }''')
    append('    const btScalar delta=next-r.impulse;r.impulse=next;', '''
    if(r.projection && (!hook || hook->op==TgsCustom) && (positionIteration || !s.m_spring))
    {
        if(positionIteration) r.projection->positionImpulse=next;
        else r.projection->velocityImpulse=next;
    }''')

    # Use the complete initial COM Jacobian for the projected rows. The
    # standard feedback finalizer performs the single joint-origin shift.
    replace('''        const btVector3 aa=r.angularOffsetA+r.initialRA.cross(v.m_linearA);
        const btVector3 ab=r.angularOffsetB+r.initialRB.cross(v.m_linearB);''',
            '''        const btVector3 aa=r.projection?v.m_angularA:r.angularOffsetA+r.initialRA.cross(v.m_linearA);
        const btVector3 ab=r.projection?v.m_angularB:r.angularOffsetB+r.initialRB.cross(v.m_linearB);''')
    replace('        feedback.m_angularImpulse+=(r.angularOffsetA+v.m_linearA.cross(r.initialRA))*r.impulse;',
            '        feedback.m_angularImpulse+=(r.projection?aa:r.angularOffsetA+v.m_linearA.cross(r.initialRA))*r.impulse;')
    return s
