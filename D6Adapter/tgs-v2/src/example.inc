    if(d.backend==D6X_TGS){
        REQUIRE(d6g_tgs_history_version()==D6G_TGS_HISTORY_V2);
        sim.setTgsIterations(4,2);
        sim.getSolverInfo().m_numIterations=5;
        sim.getSolverInfo().m_splitImpulse=false;
        sim.getSolverInfo().m_solverMode=0;
        btRigidBody target(1,nullptr,&shape,btVector3(1,1,1));
        btRigidBody follower(1,nullptr,&shape,btVector3(1,1,1));
        target.setCenterOfMassTransform(b.getCenterOfMassTransform());
        sim.addRigidBody(&target,1,0);
        const auto id=btTransform::getIdentity();
        btPhysXFixedConstraint fixed(b,target,id,id);
        OK(d6::addPhysXTGS(sim,fixed,true));
        const btVector3 zero(0,0,0);
        btPoint2PointConstraint point(b,follower,zero,zero);
        mode.flags|=D6C_APPLY;
        OK(history.configure(world,joint,&mode,sizeof mode));
        for(int mixed=0;mixed<2;++mixed){
            if(mixed){
                follower.setCenterOfMassTransform(b.getCenterOfMassTransform());
                sim.addRigidBody(&follower,1,0);
                OK(d6::addBulletPGS(sim,point,true));
            }
            for(int frame=0;frame<2;++frame){
                OK(host.step(world,&step,sizeof step));
                OK(history.report(world,joint,&observed,sizeof observed));
                REQUIRE(observed.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2));
                REQUIRE(sim.getTgsPreparedRowCount()==7 && sim.getBulletPreparedJointRowCount()==3*mixed);
                REQUIRE(sim.getInterleavedIterationCount()==5*mixed);
                REQUIRE(observed.position_seed_rows==unsigned(frame) && !observed.velocity_seed_rows);
            }
            std::printf("TGS14 mode %s warm=%u rounds=%d vx=%.9g\n",mixed?"3B":"2",
                observed.nonzero_seed_rows,sim.getInterleavedIterationCount(),double(target.getLinearVelocity().x()));
        }
        sim.removeConstraint(&point);sim.removeConstraint(&fixed);
        sim.removeRigidBody(&follower);sim.removeRigidBody(&target);
    }
