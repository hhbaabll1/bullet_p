    // Opted-in rigid SI rows only. convertJoint has already populated J.
    // Skip the host ERP/CFM assembly entirely for a selected row.
    bool prepareSI(btSolverConstraint& row,int i,const btContactSolverInfo& info,
                   const btSolverBody& a,const btSolverBody& b,btPrepared1D& out) {
        out.ready=false;
        auto reject=[&]() {
            row.m_lowerLimit=row.m_upperLimit=row.m_rhs=row.m_cfm=row.m_jacDiagABInv=0;
            row.m_overrideNumSolverIterations=0;
            s.diag.lastStatus=D6_HOST_REJECTED;
            return true; // Consume the failed row. Never fall through to Bullet ERP.
        };
        if (!s.latched || !s.advanced || !s.advanced->valid || i<0 ||
            unsigned(i)>=s.advanced->plan.active.count)
            return reject();
        const auto& plan=s.advanced->plan;
        const auto& v=plan.active.rows[i];
        const auto& scale=plan.active.mass_scale;
        const auto& ra=getRigidBodyA();
        const auto& rb=getRigidBodyB();
        const bool scaled=scale.linear0!=1 || scale.linear1!=1 ||
                          scale.angular0!=1 || scale.angular1!=1;
        const auto& la=row.m_contactNormal1;
        const auto& lb=row.m_contactNormal2;
        const auto& aa=row.m_relpos1CrossNormal;
        const auto& ab=row.m_relpos2CrossNormal;

        row.m_frictionIndex=i;
        row.m_linearResponseOffsetA=btScalar(scale.linear0)-1;
        row.m_linearResponseOffsetB=btScalar(scale.linear1)-1;
        row.m_angularComponentA=(ra.getInvInertiaTensorWorld()*aa)*ra.getAngularFactor()*scale.angular0;
        row.m_angularComponentB=(rb.getInvInertiaTensorWorld()*ab)*rb.getAngularFactor()*scale.angular1;
        // Preserve convertJoint's component order on the identity path.
        // Reuse the response actually applied by the scaled SI kernel on the
        // other path (D6Drive::finalizeSolverRow); never rescale G twice.
        const auto unscaled=[&]() {
            btScalar r=(la*ra.getInvMass()).dot(la);
            r+=(ra.getInvInertiaTensorWorld()*aa).dot(aa);
            r+=(lb*rb.getInvMass()).dot(lb);
            r+=(rb.getInvInertiaTensorWorld()*ab).dot(ab);
            return r;
        };
        const btScalar response=scaled ?
            la.length2()*ra.getInvMass()*scale.linear0+lb.length2()*rb.getInvMass()*scale.linear1+
            aa.dot(row.m_angularComponentA)+ab.dot(row.m_angularComponentB) : unscaled();
        const float r=detail::narrow(response);
        if (!(r>getPhysXTgsSettings().m_minResponseThreshold) || !std::isnormal(r) ||
            !std::isfinite(1.f/r) || !(1.f/r>0)) return reject();

        // The plan preflights J*I*J. A component-wise scaled G can round
        // across the original float threshold, so check the live row too.
        const float epsilon=std::numeric_limits<float>::epsilon();
        if (r<=epsilon || plan.classification[i]==D6_RESPONSE_TINY) {
            if (!scaled || !s.config.desc.allow_small_scaled_response) return reject();
            const btScalar native=unscaled();
            if (!std::isfinite(native) || !(native>epsilon)) return reject();
            // SI stores scale - 1. A lost nonzero response cannot be repaired
            // by a larger coefficient or by the velocity phase.
            if ((ra.getInvMass()>0 && !la.isZero() && 1+row.m_linearResponseOffsetA!=scale.linear0) ||
                (rb.getInvMass()>0 && !lb.isZero() && 1+row.m_linearResponseOffsetB!=scale.linear1))
                return reject();
        } else if (plan.classification[i]!=D6_RESPONSE_REGULAR) return reject();

        // SI folds the start velocity into both constants. Exclude all solver
        // deltas (including warm starts), but include the scheduled loads.
        const btVector3 zero(0,0,0);
        const btScalar speedA=la.dot(ra.getLinearVelocity()+(a.m_originalBody?a.m_externalForceImpulse:zero))+
                              aa.dot(ra.getAngularVelocity()+(a.m_originalBody?a.m_externalTorqueImpulse:zero));
        const btScalar speedB=lb.dot(rb.getLinearVelocity()+(b.m_originalBody?b.m_externalForceImpulse:zero))+
                              ab.dot(rb.getAngularVelocity()+(b.m_originalBody?b.m_externalTorqueImpulse:zero));
        const btScalar speed=speedA+speedB;
        const btScalar dt=info.m_timeStep;
        D6CoefficientsV1 c{};
        if (s.session.policy()->coefficients(&v,detail::narrow(dt),r,detail::narrow(speed),
                                             s.config.desc.allow_small_spring,&c)!=D6_OK ||
            !std::isfinite(c.constant) || !std::isfinite(c.unbiased) ||
            !std::isfinite(c.inverse_diagonal) || !(c.inverse_diagonal>0) ||
            !std::isfinite(c.cfm)) return reject();

        // Bounds always originate in the unconverted active row. Use the
        // physical step directly, avoiding a reciprocal round trip or dt^2.
        const float factor=(plan.limits_are_forces && (v.flags&D6_DRIVE_LIMIT))?detail::narrow(dt):1.f;
        const btScalar lower=btScalar(v.min_impulse*factor);
        const btScalar upper=btScalar(v.max_impulse*factor);
        if (!std::isfinite(lower) || !std::isfinite(upper) || lower>upper) return reject();
        row.m_lowerLimit=btMax(-getBreakingImpulseThreshold(),lower);
        row.m_upperLimit=btMin( getBreakingImpulseThreshold(),upper);
        if (row.m_lowerLimit>row.m_upperLimit) return reject();
        row.m_rhs=c.constant;
        row.m_jacDiagABInv=c.inverse_diagonal;
        row.m_cfm=c.cfm;
        out.dt=out.h=dt;
        out.response=response;
        out.initialSpeed=speed;
        out.kinematicSpeed=(ra.isKinematicObject()?speedA:btScalar(0))+
                           (rb.isKinematicObject()?speedB:btScalar(0));
        out.targetVelocity=v.velocity_target;
        out.velocityMultiplier=-row.m_jacDiagABInv;
        out.lower=row.m_lowerLimit; out.upper=row.m_upperLimit;
        out.inverseDiagonal=row.m_jacDiagABInv; out.cfm=row.m_cfm;
        out.positionRhs=row.m_rhs; out.velocityRhs=c.unbiased;
        out.positionCount=out.velocityCount=0;
        out.lastPositionRhs=out.lastVelocityRhs=0;
        out.positionImpulse=out.velocityImpulse=0;
        out.ready=true;
        return true;
    }
