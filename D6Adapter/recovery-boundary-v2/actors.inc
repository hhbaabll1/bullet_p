    if(auto* a=d6lr::current; a && a->world==this && !a->actors){
        auto& l=m_lifecycle;
        auto save=[](const auto& src){
            using List=typename std::decay<decltype(src)>::type;
            auto dst=std::make_shared<List>();dst->copyFromArray(src);return dst;
        };
        a->actors=[this,events=save(l.m_events),refs=save(l.m_suspendedCollisionRefs),
            advance=save(l.m_advance),sleep=save(l.m_sleep),wake=save(l.m_wake),
            first=l.m_firstBreak,index=l.m_substep]() {
            auto& life=m_lifecycle;
            if(life.m_running)life.endSimulation();
            life.m_events.copyFromArray(*events);
            life.m_suspendedCollisionRefs.copyFromArray(*refs);
            life.m_firstBreak=first;life.m_substep=index;
            life.m_advance.copyFromArray(*advance);
            life.m_sleep.copyFromArray(*sleep);
            life.m_wake.copyFromArray(*wake);
            // Prepared rows and contact impulses belong to the rejected run.
            m_preparedRowCount=m_bulletJointRowCount=m_bulletContactRowCount=m_interleavedIterationCount=0;
            auto& r=m_contactRouting;
            r.m_reporting=false;r.m_completed=false;r.m_solveFailed=false;
            r.m_blocks.resize(0);r.m_bodies.resize(0);r.m_bodyIndices.resize(0);
            r.m_patchHistory.clear();
            r.m_normalRows=r.m_frictionRows=r.m_torsionalRows=r.m_manifoldCount=0;
        };
        a->entered=true;
    }
