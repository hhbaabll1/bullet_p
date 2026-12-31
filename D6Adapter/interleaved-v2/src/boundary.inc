// Retain TGS responses as the actual row increments (not final J times
// the accumulated impulse). In the native path angular deltas still use
// the square-root inertia basis until this boundary.
void enterVelocity(btTwo::Session& plan,btPhysXTgsBulletSolver& bullet,
                   btAlignedObjectArray<BodyState>& bodies,bool useNative){
    auto& pool=bullet.pool();
    auto& joints=bullet.jointPool();
    const auto& slots=bullet.slots;
    if(slots.size()!=size_t(joints.size()))btHook::fail("interleaved SI row count changed");
    btModeOne::conclude(joints,slots);
    if(plan.restart){
        // Rebuild only D6 endpoints. A different component may have a valid
        // velocity even when its SI delta is not exactly representable.
        btAlignedObjectArray<btSolverBody> staged=pool;
        std::vector<unsigned char> touched(pool.size(),0);
        for(int i=0;i<joints.size();++i)if(slots[i]){
            touched[joints[i].m_solverBodyIdA]=1;
            touched[joints[i].m_solverBodyIdB]=1;
        }
        for(int i=0;i<pool.size();++i){
            staged[i].internalGetDeltaLinearVelocity().setZero();
            staged[i].internalGetDeltaAngularVelocity().setZero();
        }
        for(int i=0;i<bodies.size();++i){
            auto& state=bodies[i];
            if(!isDynamic(state) || !state.body->isActive())continue;
            int id=state.body->getCompanionId();
            if(id<0 || id>=pool.size() || pool[id].m_originalBody!=state.body)
                btHook::fail("missing active interleaved solver body");
            if(!touched[id] || !state.tgsOwned)continue;
            auto& body=staged[id];
            if(useNative){
                using btPhysXTgsNativeMath::vector;
                body.internalGetDeltaLinearVelocity()=vector(state.retained->nativeV);
                body.internalGetDeltaAngularVelocity()=vector((state.native.sqrtInverseInertia*
                    state.retained->nativeW).multiply(state.native.angularMask));
            }else{
                body.internalGetDeltaLinearVelocity()=state.retained->linear;
                body.internalGetDeltaAngularVelocity()=state.retained->angular;
            }
        }
        const bool scalar=bullet.scalarRows();
        btModeOne::replayNative(joints,staged,slots,scalar);
        if(plan.warm)btModeOne::velocitySeeds(&plan,joints,staged,slots,scalar);
        for(int i=0;i<pool.size();++i)if(touched[i] && pool[i].m_originalBody){
            auto& s=staged[i];
            if(!btConstraintVectorFinite(s.m_linearVelocity+s.m_externalForceImpulse+s.m_deltaLinearVelocity) ||
               !btConstraintVectorFinite(s.m_angularVelocity+s.m_externalTorqueImpulse+s.m_deltaAngularVelocity))
                btHook::fail("nonfinite rebuilt velocity");
            pool[i].internalGetDeltaLinearVelocity()=s.m_deltaLinearVelocity;
            pool[i].internalGetDeltaAngularVelocity()=s.m_deltaAngularVelocity;
        }
        if(useNative)for(int i=0;i<bodies.size();++i){
            auto& x=bodies[i];
            if(!x.tgsOwned || !isDynamic(x) || !x.body->isActive())continue;
            int id=x.body->getCompanionId();
            if(!touched[id])continue;
            // Import the next published velocity absolutely. Keep integrated
            // pose, elapsed time, TGS totals and the displacement accumulators.
            x.native.publishedAngular=physx::PxVec3(0.f);
            x.native.angular=physx::PxVec3(0.f);
        }
    }
    for(int i=0;i<joints.size();++i)if(slots[i])
        plan.history.at(slots[i]).velocity=btScalar(joints[i].m_appliedImpulse);
}
