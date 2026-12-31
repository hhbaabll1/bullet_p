    // TGS samples are requested during TgsBatch construction, *after* the
    // SI prepared event. Do not reuse its temporary callback lifetime.
    btTwo::LayoutRef tgsLayout;
    if(tgsHooks){
        bool watch=false;
        for(int i=0;i<rows.size();++i){
            auto* q=rows[i].projection;
            if(q && q->cache.supply){watch=true;break;}
        }
        if(watch){
            auto layout=std::make_shared<btTwo::TgsLayout>();
            auto& members=layout->members;
            auto& schedule=layout->schedule;
            auto& settings=layout->settings;
            auto identify=[&](const btTypedConstraint* joint){
                members.push_back(reinterpret_cast<uintptr_t>(joint));
                members.push_back(uintptr_t(joint->getConstraintType()));
                members.push_back(reinterpret_cast<uintptr_t>(&joint->getRigidBodyA()));
                members.push_back(reinterpret_cast<uintptr_t>(&joint->getRigidBodyB()));
            };
            members.push_back(uintptr_t(owners.size()));
            for(int i=0;i<owners.size();++i){
                auto* owner=owners[i];
                identify(owner);
                members.push_back(uintptr_t(inputs[i].m_rows.size()));
                // Preserve the CPU component budget, including per-body overrides.
                const auto local=cpu.step(&owner->getRigidBodyA(),&owner->getRigidBodyB(),step);
                schedule.push_back(local.m_positions);
                schedule.push_back(local.m_iterations);
            }
            settings={m_lengthScale,bias,m_maxLinearVelocity,m_maxAngularVelocity};
            members.push_back(uintptr_t(m_bulletJointRowCount));
            members.push_back(uintptr_t(m_bulletContactRowCount));
            if(m_bulletJointRowCount || m_bulletContactRowCount){
                schedule.push_back(bullet.iterationCount(siInfo));
                schedule.push_back(siInfo.m_splitImpulse?1:0);
                settings.push_back(siInfo.m_erp);
                settings.push_back(siInfo.m_globalCfm);
                // Count the rows actually prepared, including per-row overrides.
                const auto& pool=bullet.jointPool();
                for(int i=0;i<pool.size();++i){
                    identify(static_cast<const btTypedConstraint*>(pool[i].m_originalContactPoint));
                    schedule.push_back(pool[i].m_overrideNumSolverIterations);
                }
                for(int i=0;i<manifolds.size();++i)if(manifolds[i]->getNumContacts()){
                    members.push_back(reinterpret_cast<uintptr_t>(manifolds[i]->getBody0()));
                    members.push_back(reinterpret_cast<uintptr_t>(manifolds[i]->getBody1()));
                    members.push_back(uintptr_t(manifolds[i]->getNumContacts()));
                }
            }
            tgsLayout=std::move(layout);
        }
    }
