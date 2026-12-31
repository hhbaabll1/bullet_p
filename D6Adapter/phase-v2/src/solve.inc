        // Strict paired SI. The same body/constraint pool survives both
        // scans. No second setup, external-force pass or time advance.
        auto* run=btHook::forSolver(this);
        auto* plan=run?btTwo::get(run->world):nullptr;
        if(plan){
            auto& bodiesPool=m_tmpSolverBodyPool;
            auto& pool=m_tmpSolverNonContactConstraintPool;
            if(run->mixed || plan->solver!=this || numManifolds || run->si.rows.size()!=size_t(pool.size()))
                btHook::fail("invalid two-phase group");
            std::vector<btPrepared1D*> active;
            active.reserve(pool.size());
            for(int i=0;i<pool.size();++i){
                auto& r=pool[i];
                auto* owner=static_cast<btTypedConstraint*>(r.m_originalContactPoint);
                auto* ext=dynamic_cast<btBackendPreparation*>(owner);
                auto* p=ext?ext->prepared1D(r.m_frictionIndex):nullptr;
                if(!p || !p->ready || !p->program.run || !plan->owners.count(owner) ||
                   p->dt!=infoGlobal.m_timeStep || !std::isfinite(p->velocityRhs) ||
                   (plan->restart && !(r.m_lowerLimit<=0 && r.m_upperLimit>=0)))
                    btHook::fail("two-phase row or feasible seed required");
                active.push_back(p);
                auto& h=plan->history[p];
                h.position=btScalar(r.m_appliedImpulse);
                h.positionApplied=run->si.rows[i].seeded;
            }
            btContactSolverInfo phase=infoGlobal;
            phase.m_leastSquaresResidualThreshold=-1;
            auto scan=[&](bool position,int count) {
                phase.m_numIterations=m_maxOverrideNumSolverIterations=count;
                run->siPhase=position?BT_HOOK_POSITION:BT_HOOK_VELOCITY;
                for(int i=0;i<pool.size();++i)pool[i].m_overrideNumSolverIterations=count;
                for(int iteration=0;iteration<count;++iteration){
                    sweeps.begin(iteration,true,position);
                    btRowDetail::Scope current(this,sweeps.index());
                    m_leastSquaresResidual=solveSingleIteration(iteration,bodies,numBodies,manifoldPtr,
                        numManifolds,constraints,numConstraints,phase,debugDrawer);
                    sweeps.finish(iteration);
                    for(auto* p:active)if(p->program.failed)btHook::fail("two-phase row update failed");
                }
                ++m_analyticsData.m_numSolverCalls;
                m_analyticsData.m_numIterationsUsed=count;
                m_analyticsData.m_numBodies=numBodies;
                m_analyticsData.m_numContactManifolds=0;
                m_analyticsData.m_remainingLeastSquaresResidual=m_leastSquaresResidual;
            };
            scan(true,plan->positions);
            for(int i=0;i<bodiesPool.size();++i){
                const auto& b=bodiesPool[i];
                if(!b.m_originalBody || b.m_originalBody->isStaticOrKinematicObject())continue;
                auto entry=plan->motion.emplace(b.m_originalBody,btTwo::Motion{});
                if(!entry.second)btHook::fail("duplicate motion capture");
                auto& snapshot=entry.first->second;
                @CAPTURE@
                if(!btHook::siFinite(snapshot.linear) || !btHook::siFinite(snapshot.angular))
                    btHook::fail("nonfinite integration velocity");
            }
            // Conclude each row before the very first velocity observation.
            for(int i=0;i<pool.size();++i)pool[i].m_rhs=active[i]->velocityRhs;
            if(plan->restart){
                @RESTART@
                if(plan->warm){
                    // These totals were validated in the first phase. A
                    // failing velocity seed aborts the entire SI scratch pool.
                    const bool scalar=getActiveConstraintRowSolverGeneric()==getScalarConstraintRowSolverGeneric();
                    for(int i=0;i<pool.size();++i){
                        auto& h=plan->history.at(active[i]);
                        if(!h.hasVelocity)continue;
                        auto& r=pool[i];
                        btHook::siValidate(r,h.velocitySeed);
                        if(h.velocitySeed!=0)btHook::siApplyPair(r,bodiesPool[r.m_solverBodyIdA],
                            bodiesPool[r.m_solverBodyIdB],h.velocitySeed,scalar);
                        r.m_appliedImpulse=h.velocitySeed;
                        h.velocityApplied=true;
                    }
                }
            }
            for(int i=0;i<pool.size();++i)
                plan->history.at(active[i]).velocity=btScalar(pool[i].m_appliedImpulse);
            scan(false,plan->velocities);
            return 0;
        }
