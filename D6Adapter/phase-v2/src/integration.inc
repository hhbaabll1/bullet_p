        if(auto* paired=btTwo::get(this)){
            if(paired->solver!=getConstraintSolver() || !btHook::forWorld(this) ||
               getDispatcher()->getNumManifolds()!=0)
                btHook::fail("strict SI requires its paired solver and a contact-free world");
            // Preflight the entire world, including changed topology in a
            // user callback, before the first SI island can write back.
            if(!paired->preflight())btHook::fail("phase pairing or topology changed");
            const auto& settings=getSolverInfo();
            if(settings.m_splitImpulse || (settings.m_solverMode&(SOLVER_USE_WARMSTARTING|SOLVER_RANDMIZE_ORDER)))
                btHook::fail("incompatible SI policy");
        }
        btDiscreteDynamicsWorld::solveConstraints(getSolverInfo());
        auto* paired=btTwo::get(this);
        if(paired){
            for(auto& f:paired->stage)f(false);
            for(auto& kv:paired->motion){
                auto* b=kv.first;auto& m=kv.second;
                m.finalLinear=b->getLinearVelocity();m.finalAngular=b->getAngularVelocity();
                b->setLinearVelocity(m.linear);b->setAngularVelocity(m.angular);
            }
            auto restore=[&](bool ok){
                for(auto& kv:paired->motion){
                    auto* b=kv.first;auto& m=kv.second;
                    b->setLinearVelocity(m.finalLinear);b->setAngularVelocity(m.finalAngular);
                    m.integrated=ok;
                }
            };
            try {integrateTransforms(dt);}
            catch(...){restore(false);throw;}
            restore(true);
        }else integrateTransforms(dt);
