        btRigidBody follower(1,nullptr,&shape,btVector3(1,1,1));
        follower.setCenterOfMassTransform(b.getCenterOfMassTransform());
        sim.addRigidBody(&follower,1,0);
        const btVector3 zero(0,0,0);
        btPoint2PointConstraint point(b,follower,zero,zero);
        btJointFeedback feedback{};
        point.setJointFeedback(&feedback);
        OK(d6::addBulletPGS(sim,point,true));
        // Ordinary shared SI. Then opt the same world into paired operation.
        OK(host.step(world,&step,sizeof step));
        REQUIRE(follower.getLinearVelocity().length2()>0);
        p.flags|=D6T_NATIVE;
        OK(phases.step(world,&p,sizeof p,&step,sizeof step));
        D6TTraceV2 mixed{};
        OK(phases.read(world,joint,&mixed,sizeof mixed));
        REQUIRE(mixed.integrated==2 && mixed.flags==p.flags);
        REQUIRE(feedback.m_appliedForceBodyA.length2()>0);
        std::printf("mode one P2P vx=%.9g force=%.9g\n",double(follower.getLinearVelocity().x()),
                    double(feedback.m_appliedForceBodyB.x()));
        sim.removeConstraint(&point);
        sim.removeRigidBody(&follower);
