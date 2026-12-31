        // Same SI pair, now sharing b with a migrated TGS joint.
        btRigidBody target(1,nullptr,&shape,btVector3(1,1,1));
        target.setCenterOfMassTransform(b.getCenterOfMassTransform());
        sim.addRigidBody(&target,1,0);
        auto id=btTransform::getIdentity();
        btPhysXFixedConstraint fixed(b,target,id,id);
        OK(d6::addPhysXTGS(sim,fixed,true));
        sim.setTgsIterations(4,1);
        p.flags|=D6T_INTERLEAVED;
        for(int i=0;i<2;++i){
            OK(phases.step(world,&p,sizeof p,&step,sizeof step));
            OK(phases.read(world,joint,&mixed,sizeof mixed));
            REQUIRE(sim.getInterleavedIterationCount()==5 && sim.getTgsPreparedRowCount()==6);
            REQUIRE(mixed.integrated==2 && mixed.flags==p.flags && mixed.count==1);
        }
        std::printf("mode 3A rounds=%d tgs_rows=%d vx=%.9g\n",sim.getInterleavedIterationCount(),
                    sim.getTgsPreparedRowCount(),double(target.getLinearVelocity().x()));
        sim.removeConstraint(&fixed);
        sim.removeRigidBody(&target);
