struct RestartState
{
	btAlignedObjectArray<unsigned char> tree;
	btPhysXContactPatchCache patches;
	btTransform a,b;
};

// Optional continuous collision probes. The two link probes share the driven
// articulation with the loaded contact chain, but have independent slider axes.
struct SweepProbes
{
	btSphereShape ball{btScalar(.125)};
	btBoxShape plate{btVector3(.125,4,1)};
	btRigidBody right{0,nullptr,&plate},left{0,nullptr,&plate},body{1,nullptr,&ball,unit};
	btCollisionObject* actor[2]={nullptr,nullptr};

	bool add(const Spec& s,btPhysXArticulationDynamicsWorld& w,btPhysXArticulation& tree)
	{
		if (!s.probes) return true;
		auto& r=w.getContactRouting();
		btPhysXContactSceneShapeSettings material;
		material.m_material.m_values.m_restitution=s.probes==1 ? 1 : 0;
		material.m_material.m_values.m_staticFriction=material.m_material.m_values.m_dynamicFriction=0;
		right.setCenterOfMassTransform(ContactAcceptance::at(btVector3(0,4,0)));
		w.addRigidBody(&right,32,16);
		ACCEPT_STATUS(r.setSceneShapeSettings(right,material));
		if (s.probes==1)
		{
			left.setCenterOfMassTransform(ContactAcceptance::at(btVector3(-2.5,4,0)));
			w.addRigidBody(&left,32,16);
			ACCEPT_STATUS(r.setSceneShapeSettings(left,material));
			body.setCenterOfMassTransform(ContactAcceptance::at(s.probeStart(0)));
			btPhysXTgsRigidBodySettings settings;
			settings.m_positionIterations=s.positions;
			settings.m_velocityIterations=s.velocities;
			ACCEPT(body.setPhysXTgsRigidBodySettings(settings));
			body.setLinearVelocity(X*s.probeSpeed());
			body.setActivationState(DISABLE_DEACTIVATION);
			w.addRigidBody(&body,16,32);
			actor[0]=&body;
		}
		for (int i=0;i<s.probes;++i)
		{
			if (s.probes==2)
			{
				ACCEPT_STATUS(w.setLinkCollisionShape(tree,2+i,&ball,16,32));
				actor[i]=w.getLinkCollider(tree,2+i);
			}
			ACCEPT(actor[i]);
			ACCEPT_STATUS(r.setSceneShapeSettings(*actor[i],material));
			btPhysXCcdBodySettings ccd;
			ccd.m_enableCcd=true;
			ACCEPT_STATUS(r.setSceneCcdBodySettings(*actor[i],ccd));
		}
		return true;
	}
	bool sample(const Spec& s,btPhysXArticulationDynamicsWorld& w,btPhysXArticulation& tree,Sample& f)
	{
		if (!s.probes) return true;
		auto& r=w.getContactRouting();
		const auto& hits=r.getSceneCcdContacts();
		ACCEPT(!r.getSceneNarrowPhaseStatistics().m_ccdUnsupported);
		for (int i=0;i<s.probes;++i)
		{
			auto& p=f.probe[i];
			p.x=actor[i]->getWorldTransform().getOrigin().x();
			p.v=s.probes==1 ? body.getLinearVelocity().x() : tree.getLinkState(2+i)->m_linearVelocity.x();
			for (int k=0;k<hits.size();++k)
			{
				const auto& hit=hits[k];
				if (hit.m_shapes[0].m_object!=actor[i] && hit.m_shapes[1].m_object!=actor[i]) continue;
				ACCEPT(hit.m_responded && hit.m_pass>=0 && hit.m_pass<s.passes);
				if (hit.m_normalImpulse>1e-6) ++p.hits;
				p.impulse+=hit.m_normalImpulse;
			}
		}
		return true;
	}
	void remove(const Spec& s,btPhysXArticulationDynamicsWorld& w)
	{
		if (s.probes==1) { w.removeRigidBody(&body); w.removeRigidBody(&left); }
		if (s.probes) w.removeRigidBody(&right);
	}
};
