D6Status phaseStep(H w,const D6TOptionsV2* opt,uint32_t bytes,const D6XStepV2* tick,uint32_t size){
    if(auto rc=check(opt,bytes))return rc;
    const auto o=*opt;
    if(!o.position_iterations || !o.velocity_iterations ||
       uint64_t(o.position_iterations)+o.velocity_iterations>uint64_t(std::numeric_limits<int>::max()))
        return D6X_RANGE;
    if(o.flags&~15u)return D6_INVALID;
    if(btTwo::current)return D6_BUSY;
    return drive(w,tick,size,[&](Context& c,const D6XStepV2& step,btScalar dt)->D6Status{
        auto& world=c.world;
        c.collect();
        const auto& info=world.getSolverInfo();
        if(info.m_splitImpulse || (info.m_solverMode&(SOLVER_USE_WARMSTARTING|SOLVER_RANDMIZE_ORDER)) ||
           !std::isfinite(1.f/float(dt)) || !world.getConstraintSolver() ||
           world.getConstraintSolver()->getSolverType()!=BT_SEQUENTIAL_IMPULSE_SOLVER)return D6_UNSUPPORTED;
        btTwo::Session plan;
        plan.world=&world;plan.solver=world.getConstraintSolver();
        plan.positions=int(o.position_iterations);plan.velocities=int(o.velocity_iterations);
        plan.flags=o.flags;plan.restart=o.flags&D6T_RESTART;plan.warm=o.flags&D6T_WARM;
        plan.allowScaled=o.flags&D6T_ALLOW_SCALED;plan.kinematic=o.flags&D6T_KINEMATIC;
        for(auto& item:c.joints)if(item.second.sweeps>=0){
            auto* q=item.second.joint.coordinate();
            if(q)plan.owners.insert(q);
        }
        if(plan.owners.empty())return D6_UNSUPPORTED;
        plan.preflight=[&](){
            if(plan.solver!=world.getConstraintSolver() ||
                (plan.kinematic && !world.getSimulationIslandManager()->getSplitIslands()))return false;
            const btVector3 one(1,1,1),zero(0,0,0);
            for(int i=0;i<world.getNumConstraints();++i){
                auto* a=world.getConstraint(i);
                if(!a->isEnabled() || a->isPhysXBroken())continue;
                if(!plan.owners.count(a) || world.getConstraintBackend(a)!=BT_CONSTRAINT_BACKEND_BULLET ||
                    a->getOverrideNumSolverIterations()>0 || a->getJointFeedback() ||
                    a->getBreakingImpulseThreshold()!=SIMD_INFINITY)return false;
                for(auto* b:{&a->getRigidBodyA(),&a->getRigidBodyB()}){
                    if(b->getLinearFactor()!=one || b->getAngularFactor()!=one || b->getCcdMotionThreshold()!=0)
                        return false;
                    if(b->isKinematicObject()){
                        const auto& other=(b==&a->getRigidBodyA()?a->getRigidBodyB():a->getRigidBodyA());
                        if(other.isStaticOrKinematicObject() || !(other.getInvMass()>0))return false;
                        if(!plan.kinematic || b->getInvMass()!=0 || b->getInvInertiaDiagLocal()!=zero ||
                           b->getTotalForce()!=zero || b->getTotalTorque()!=zero)return false;
                        for(int j=0;j<3;++j)if(!std::isfinite(b->getLinearVelocity()[j]) ||
                            !std::isfinite(b->getAngularVelocity()[j]) || b->getInvInertiaTensorWorld()[j]!=zero)
                            return false;
                    }
                }
            }
            return true;
        };
        if(!plan.preflight())return D6_UNSUPPORTED;
        struct Pairing {
            btContactSolverInfo& info;
            int batch;
            Pairing(btTwo::Session& p,btContactSolverInfo& i):info(i),batch(i.m_minimumSolverBatchSize){
                if(p.kinematic)info.m_minimumSolverBatchSize=1;
                btTwo::current=&p;
            }
            ~Pairing(){btTwo::current=nullptr;info.m_minimumSolverBatchSize=batch;}
        } pairing(plan,world.getSolverInfo());
        for(unsigned sub=0;sub<step.substeps;++sub){
            plan.stage.clear();plan.motion.clear();plan.history.clear();
            if(world.stepSimulation(dt,1,dt)!=1){
                if(auto rc=world.lastStatus())return rc;
                return d6::D6_HOST_REJECTED;
            }
        }
        return D6_OK;
    });
}
D6Status readPhase(H w,H j,D6TTraceV2* out,uint32_t n) {
    return publish(out,n,[&](D6TTraceV2& v) {
        return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.phaseSample(v);});
    });
}
} // private
D6Status phaseTable(uint32_t size,void* out) {
    if(!out)return D6_INVALID;
    if(size!=sizeof(D6THostV2))return D6_BUFFER_SIZE;
    if(btTwo::version()!=D6T_ABI_V2)return D6_UNSUPPORTED;
    const D6THostV2 table{D6T_ABI_V2,size,sizeof(D6TOptionsV2),sizeof(D6TTraceV2),
        sizeof(btScalar),0,phaseStep,readPhase};
    std::memcpy(out,&table,sizeof table);return D6_OK;
}
