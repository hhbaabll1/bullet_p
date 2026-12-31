    if(auto* a=d6lr::current; a && a->route==this && !a->scene){
        auto& scene=*m_scene;
        // Keep semantic identity and touch counts. A manifold is owned by
        // the dispatcher. Never retain a pointer to its speculative version.
        auto pairs=std::make_shared<decltype(scene.m_pairs)>();
        for(const auto& e:scene.m_pairs){
            auto& v=(*pairs)[e.first]; const auto& p=e.second;
            v.m_shapes[0]=p.m_shapes[0];v.m_shapes[1]=p.m_shapes[1];
            v.m_flags=p.m_flags;v.m_pass=p.m_pass;v.m_id=p.m_id;
            v.m_filter=p.m_filter;v.m_decision=p.m_decision;
            v.m_tracked=p.m_tracked;v.m_dirty=p.m_dirty;
            v.m_first=p.m_first;v.m_last=p.m_last;v.m_counted=p.m_counted;
            v.m_touch=p.m_touch;v.m_trigger=p.m_trigger;v.m_patch=p.m_patch;
        }
        auto pending=std::make_shared<decltype(scene.m_pending)>();
        pending->copyFromArray(scene.m_pending);
        a->scene=[this,pairs,pending,objects=scene.m_objects,touches=scene.m_actorTouches,
                  estimates=scene.m_estimates,pass=scene.m_pass,next=scene.m_nextPair,
                  shape=scene.m_nextShape,actor=scene.m_nextActor,stats=scene.m_statistics,
                  capacity=scene.m_buffer.m_capacityBytes,serial=m_serial,mid=m_nextManifoldId]() mutable {
            auto& s=*m_scene;
            s.m_busy=s.m_simulating=s.m_collectingTouches=false;
            s.m_substep=-1;s.resetPairs();s.m_frames.clear();
            s.m_cpuBroadPhase.reset();s.m_cpuPairs.clear();s.m_owned.clear();
            s.m_discreteLost.clear();s.m_ccdStart.clear();
            s.m_buffer.m_capacityBytes=capacity;s.m_pending.copyFromArray(*pending);
            s.m_objects.swap(objects);s.m_pairs.swap(*pairs);
            s.m_actorTouches.swap(touches);s.m_estimates.swap(estimates);
            s.m_pass=pass;s.m_nextPair=next;s.m_nextShape=shape;s.m_nextActor=actor;
            s.m_statistics=stats;
            m_serial=serial;m_nextManifoldId=mid;
            for(auto& e:s.m_pairs)if(e.second.m_tracked)s.m_tracked.emplace(e.second.m_id,&e.second);
        };
    }
