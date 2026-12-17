/* Bullet CPU contact extension. Bullet zlib license.
 * Included by btPhysXContactScene.cpp. Discrete TGS has already integrated
 * the end poses. The CCD pass edits trajectories, never the discrete rows.
 */
btConstraintStatus btPhysXContactRouting::setSceneCcdBodySettings(btCollisionObject& object,
	const btPhysXCcdBodySettings& settings)
{
	if (!m_scene || m_scene->m_busy || m_scene->m_simulating || !contains(object))
		return invalid("CCD settings require a registered actor between substeps");
	if (!(settings.m_minAdvanceCoefficient >= 0 && settings.m_minAdvanceCoefficient <= 1))
		return invalid("invalid minimum CCD advance");
	if (settings.m_enableCcd && (object.isStaticOrKinematicObject() || !supportedEndpoint(object,true)))
		return invalid("sweep CCD requires a dynamic body/link without Bullet motion clamping");
	m_scene->m_objects[&object].m_ccd = settings;
	return btConstraintStatus();
}

btPhysXCcdBodySettings btPhysXContactRouting::getSceneCcdBodySettings(const btCollisionObject& object) const
{
	if (m_scene)
	{
		const auto i = m_scene->m_objects.find(&object);
		if (i != m_scene->m_objects.end()) return i->second.m_ccd;
	}
	return btPhysXCcdBodySettings();
}

const btAlignedObjectArray<btPhysXCcdContact>& btPhysXContactRouting::getSceneCcdContacts() const
{
	static const btAlignedObjectArray<btPhysXCcdContact> empty;
	return m_scene ? m_scene->m_ccdContacts : empty;
}

btConstraintStatus btPhysXContactRouting::solveSceneCcd(btScalar dt)
{
	if (!m_scene || !m_scene->m_parameters.m_enableCcd) return btConstraintStatus();
	if (m_status.isOk())
	{
		m_scene->m_busy = true;
		if (m_scene->m_postBeforeCcd) m_scene->collectPostSolverVelocities();
		m_scene->solveCcd(dt);
		m_scene->m_busy = false;
	}
	return m_status;
}

namespace
{
btTransform ccdInterpolate(const btTransform& a, const btTransform& b, btScalar fraction)
{
	return btTransform(a.getRotation().slerp(b.getRotation(),fraction).normalized(),
		a.getOrigin().lerp(b.getOrigin(),fraction));
}

btTransform ccdAdvance(const btTransform& pose, const btVector3& linear, const btVector3& angular, btScalar dt)
{
	btQuaternion rotation = pose.getRotation();
	const btScalar speed = angular.length();
	if (speed > btScalar(1e-20)) rotation *= btQuaternion(angular/speed,speed*dt);
	return btTransform(rotation.normalized(),pose.getOrigin()+linear*dt);
}
}

struct btPhysXContactRouting::Scene::Sweep
{
	struct Actor
	{
		btCollisionObject* object;
		ShapeObject* entry;
		btPhysXArticulation* tree = nullptr;
		const btAlignedObjectArray<btScalar>* armature = nullptr;
		int link = -1;
		btTransform start, end;
		btVector3 linear, angular;
		bool moving = false, done = false, fast = false;
		btScalar left = 1, base = 0;
	};
	struct Proxy
	{
		Actor* actor;
		const Leaf* leaf;
		btVector3 lo,hi;
		int id() const { return actor->object->getBroadphaseHandle()->m_uniqueId; }
	};
	struct Candidate
	{
		Proxy* side[2];
		Pair* pair;
		const Choice* choice;
		btPhysXCcdSweepHit hit;
		btScalar base = 0, time = 1;
		bool processed = false;
	};
	Scene& scene;
	btPhysXContactRouting& routing;
	const btPhysXContactSceneParameters& config;
	const btScalar dt;
	int pass = 0;
	std::vector<Actor> actors;
	std::vector<Proxy> proxies;
	std::vector<Candidate> pairs;

	Sweep(Scene& owner, btScalar step)
		: scene(owner), routing(owner.m_routing), config(owner.m_parameters), dt(step) {}

	void collect()
	{
		auto& world = scene.world();
		for (int i=0; i<world.getNumCollisionObjects(); ++i)
		{
			auto* object = world.getCollisionObjectArray()[i];
			auto item = scene.m_objects.find(object);
			if (item == scene.m_objects.end() || item->second.m_refresh != scene.m_pass ||
				!object->getBroadphaseHandle() || object->getActivationState()==DISABLE_SIMULATION) continue;
			if (!routing.supportedEndpoint(*object,world.getDispatchInfo().m_useContinuous))
			{
				if (item->second.m_ccd.m_enableCcd) scene.error("incompatible CCD endpoint");
				continue;
			}
			actors.emplace_back();
			auto& a = actors.back();
			a.object = object;
			a.entry = &item->second;
			a.start = a.entry->m_lastPose;
			a.end = object->getWorldTransform();
			if (routing.m_articulationWorld)
				a.tree = routing.m_articulationWorld->ccdTree(*object,a.link,a.armature);
			routing.sceneVelocity(*object,a.linear,a.angular);
			a.moving = !object->isStaticOrKinematicObject() && (a.tree || btRigidBody::upcast(object));
			if (object->isKinematicObject())
			{
				// A PhysX target is published by endSubstep after CCD. Bullet
				// motion states, in contrast, have already published the end.
				const auto* kinematic = btRigidBody::upcast(object);
				btTransform target;
				if (kinematic && kinematic->getPhysXKinematicTarget(target)) a.end = target;
				else a.start = ccdAdvance(a.end,a.linear,a.angular,-dt);
			}
			else if (!a.moving) { a.linear.setZero(); a.angular.setZero(); }
		}
	}

	bool bounds()
	{
		proxies.clear();
		pairs.clear();
		bool active = false;
		for (Actor& a : actors)
		{
			a.base = 0;
			a.done = a.fast = false;
			for (const Leaf& leaf : a.entry->m_leaves)
			{
				if (!leaf.m_built || !leaf.m_settings.m_enabled || leaf.m_settings.m_trigger) continue;
				const auto from = a.start*leaf.m_localPose, to = a.end*leaf.m_localPose;
				Proxy p;
				p.actor = &a;
				p.leaf = &leaf;
				btVector3 lo,hi;
				if (!leaf.m_geometry.bounds(from,p.lo,p.hi) || !leaf.m_geometry.bounds(to,lo,hi))
				{
					scene.error("invalid CCD bounds");
					return false;
				}
				p.lo.setMin(lo);
				p.hi.setMax(hi);
				const btScalar offset = leaf.m_settings.m_endpoint.m_contactOffset;
				p.lo -= btVector3(offset,offset,offset);
				p.hi += btVector3(offset,offset,offset);
				proxies.push_back(p);
				if (a.moving && a.entry->m_ccd.m_enableCcd)
				{
					const btScalar limit = leaf.m_geometry.ccdThreshold();
					if ((from.getOrigin()-to.getOrigin()).length2() >= limit*limit)
						active = a.fast = true;
				}
			}
		}
		return active;
	}

	bool eligible(Proxy& a, Proxy& b)
	{
		if (a.actor == b.actor || (!a.actor->fast && !b.actor->fast)) return false;
		const auto& policy=routing.getCpuScene().settings();
		if (policy.m_enabled && policy.m_broadPhase==BT_PHYSX_CPU_MBP)
		{
			bool shared=false;
			for (const auto& region : policy.m_regions)
				if (TestAabbAgainstAabb2(a.lo,a.hi,region.m_min,region.m_max) &&
					TestAabbAgainstAabb2(b.lo,b.hi,region.m_min,region.m_max))
				{
					shared=true;
					break;
				}
			if (!shared) return false;
		}
		auto& x = *a.actor->object;
		auto& y = *b.actor->object;
		auto* u = x.getBroadphaseHandle();
		auto* v = y.getBroadphaseHandle();
		auto* filter = scene.world().getPairCache()->getOverlapFilterCallback();
		if (filter ? !filter->needBroadphaseCollision(u,v) :
			(!(u->m_collisionFilterGroup & v->m_collisionFilterMask) || !(v->m_collisionFilterGroup & u->m_collisionFilterMask)))
			return false;
		if (!x.checkCollideWith(&y) || !y.checkCollideWith(&x) ||
			routing.getPairBackend(x,y) != BT_CONSTRAINT_BACKEND_PHYSX_TGS) return false;
		if ((a.actor->tree && b.actor->tree) || !a.leaf->m_geometry.supportsSweepCcd(b.leaf->m_geometry))
		{
			++scene.m_statistics.m_ccdUnsupported;
			return false;
		}
		return true;
	}

	void query(Candidate& c, btScalar base)
	{
		const Proxy& a = *c.side[0];
		const Proxy& b = *c.side[1];
		const auto begin = [base](const Proxy& proxy)
		{
			const Actor& x = *proxy.actor;
			const btScalar t = (base-x.base)/(1-x.base);
			return ccdInterpolate(x.start,x.end,t)*proxy.leaf->m_localPose;
		};
		++scene.m_statistics.m_ccdSweeps;
		const btScalar rest = a.leaf->m_settings.m_endpoint.m_restOffset+b.leaf->m_settings.m_endpoint.m_restOffset;
		if (!a.leaf->m_geometry.sweepCcd(b.leaf->m_geometry,begin(a),a.actor->end*a.leaf->m_localPose,
			begin(b),b.actor->end*b.leaf->m_localPose,rest,config.m_ccdThreshold,c.hit))
			scene.error("invalid native CCD sweep or custom callback");
		c.base = base;
		c.time = c.hit.m_hit ? base+(1-base)*c.hit.m_fraction : 1;
	}

	void candidates()
	{
		std::sort(proxies.begin(),proxies.end(),[](const Proxy& a, const Proxy& b) {
			if (a.lo.x()!=b.lo.x()) return a.lo.x()<b.lo.x();
			if (a.id()!=b.id()) return a.id()<b.id();
			return a.leaf->m_ref.m_leaf<b.leaf->m_ref.m_leaf;
		});
		for (size_t i=0; i<proxies.size(); ++i)
			for (size_t j=i+1; j<proxies.size() && proxies[j].lo.x()<=proxies[i].hi.x(); ++j)
			{
				auto* a = &proxies[i];
				auto* b = &proxies[j];
				if (!TestAabbAgainstAabb2(a->lo,a->hi,b->lo,b->hi)) continue;
				if (a->id()>b->id()) std::swap(a,b);
				if (!eligible(*a,*b)) continue;
				Pair& pair = scene.m_pairs[Key(a->id(),b->id(),a->leaf->m_ref.m_leaf,b->leaf->m_ref.m_leaf)];
				if (pair.m_pass != scene.m_pass)
				{
					pair.m_pass = scene.m_pass;
					pair.m_flags = scene.filter(pair,*a->leaf,*b->leaf,false);
				}
				if (!(pair.m_flags & BT_PHYSX_SCENE_DETECT_CCD)) continue;
				const int choice = routing.findChoice(a->actor->object,b->actor->object);
				pairs.emplace_back();
				auto& c = pairs.back();
				c.side[0] = a;
				c.side[1] = b;
				c.pair = &pair;
				c.choice = choice < 0 ? nullptr : &routing.m_choices[choice];
				query(c,0);
			}
	}

	btPhysXArticulationVelocityDelta response(const Actor& a, const btVector3& impulse)
	{
		btPhysXArticulationResponse mass;
		btPhysXArticulationVelocityDelta result;
		auto status = mass.prepare(*a.tree,*a.armature);
		if (status.isOk())
		{
			btAlignedObjectArray<btSpatialForceVector> forces;
			forces.resize(a.tree->getLinkCount(),btSpatialForceVector());
			forces[a.link] = btSpatialForceVector(btVector3(0,0,0),impulse);
			status = mass.computeImpulseResponse(forces,btAlignedObjectArray<btScalar>(),result);
		}
		if (!status.isOk()) routing.m_status = status;
		return result;
	}

	btScalar inverseMass(const Actor& a, const btVector3& n)
	{
		if (!a.moving) return 0;
		if (!a.tree) return btRigidBody::upcast(a.object)->getInvMass();
		const auto d = response(a,n);
		return routing.m_status.isOk() ? btMax(btScalar(0),d.m_links[a.link].getLinear().dot(n)) : 0;
	}

	// With a fixed root and no internal coupling, different root branches have
	// independent mass responses. A sweep on one must not clip the other
	// branches or consume their remaining CCD passes.
	static int branch(const btPhysXArticulation& tree,int link)
	{
		while (link>0 && tree.getLink(link)->m_parentIndex>0)
			link=tree.getLink(link)->m_parentIndex;
		return link;
	}

	void advanceTree(Actor& a, const btVector3& impulse, btScalar fraction, btScalar remaining, btScalar extra, bool clip)
	{
		// Authoritative reduced coordinates must stay consistent with every collider.
		auto& tree = *a.tree;
		const auto delta = response(a,impulse);
		if (!routing.m_status.isOk()) return;
		auto& prev = scene.m_ccdStart[&tree];
		auto state = tree.getState();
		const bool independent=tree.hasFixedBase() && tree.getCouplings().empty();
		const int hitBranch=independent ? branch(tree,a.link) : -1;
		const auto comToActor = tree.getLinkState(0)->m_comWorld.inverseTimes(state.m_rootPose);
		state.m_rootLinearVelocity += delta.m_links[0].getLinear();
		state.m_rootAngularVelocity += delta.m_links[0].getAngular();
		const auto com = ccdInterpolate(prev.m_rootPose*comToActor.inverse(),tree.getLinkState(0)->m_comWorld,fraction);
		const auto end = ccdAdvance(com,state.m_rootLinearVelocity,state.m_rootAngularVelocity,remaining);
		prev.m_rootPose = ccdInterpolate(com,end,extra)*comToActor;
		state.m_rootPose = clip ? prev.m_rootPose : end*comToActor;
		for (int i=0; i<tree.getDofCount(); ++i)
		{
			if (independent && branch(tree,tree.getDof(i)->m_linkIndex)!=hitBranch) continue;
			state.m_jointVelocity[i] += delta.m_joints[i];
			const btScalar impact = prev.m_jointPosition[i]*(1-fraction) + state.m_jointPosition[i]*fraction;
			const btScalar distance = remaining*state.m_jointVelocity[i];
			prev.m_jointPosition[i] = impact+distance*extra;
			state.m_jointPosition[i] = clip ? prev.m_jointPosition[i] : impact+distance;
		}
		btAlignedObjectArray<btPhysXArticulationLinkState> links;
		routing.m_status = tree.evaluateState(prev,links);
		if (routing.m_status.isOk()) routing.m_status = routing.m_articulationWorld->commitCcd(tree,state);
		if (!routing.m_status.isOk()) return;
		for (auto& link : actors)
			if (link.tree == &tree && (!independent || branch(tree,link.link)==hitBranch))
			{
				link.start = links[link.link].m_comWorld;
				link.end = link.object->getWorldTransform();
				routing.sceneVelocity(*link.object,link.linear,link.angular);
				link.done = true;
				link.base = fraction;
				link.left = btMax(link.left*(1-fraction)*(1-extra),btScalar(.01));
			}
	}

	void advance(Actor& a, const btVector3& impulse, btScalar fraction, btScalar extra, bool clip)
	{
		if (!a.moving || a.done) return;
		const btScalar remaining = dt*(1-fraction);
		if (a.tree)
		{
			advanceTree(a,impulse,fraction,remaining,extra,clip);
			return;
		}
		auto* rigid = btRigidBody::upcast(a.object);
		a.linear += (impulse * rigid->getInvMass()) * rigid->getLinearFactor();
		a.start = ccdInterpolate(a.start,a.end,fraction);
		a.end = ccdAdvance(a.start,a.linear,a.angular,remaining);
		if (extra>0) a.start = ccdInterpolate(a.start,a.end,extra);
		if (clip) a.end = a.start;
		if (!btConstraintTransformValid(a.end) || !btConstraintVectorFinite(a.linear))
		{
			scene.error("CCD response overflow");
			return;
		}
		a.base = fraction;
		a.left = btMax(a.left*(1-fraction)*(1-extra),btScalar(.01));
		a.done = true;
		rigid->setLinearVelocity(a.linear);
		rigid->setCenterOfMassTransform(a.end);
		rigid->setInterpolationWorldTransform(a.end);
		rigid->setInterpolationLinearVelocity(a.linear);
		rigid->activate();
		scene.world().updateSingleAabb(rigid);
	}

	bool prepare(Candidate& c, btPhysXCcdContact& out, btScalar scale[2])
	{
		const auto& hit = c.hit;
		auto& pair = *c.pair;
		auto& point = out.m_point;
		out.m_pairId = pair.m_id;
		out.m_pass = pass;
		out.m_fraction = hit.m_fraction;
		out.m_penetration = hit.m_penetration;
		point.m_position = hit.m_position;
		point.m_normal = hit.m_normal;
		const auto* settings = c.choice ? &c.choice->m_settings : nullptr;
		auto status = scene.resolveMaterial(pair,*c.side[0]->leaf,*c.side[1]->leaf,settings,hit.m_part,hit.m_face,point);
		if (!status.isOk()) { routing.m_status = status; return false; }
		btScalar limit = FLT_MAX;
		for (int i=0; i<2; ++i)
		{
			const Actor& a = *c.side[i]->actor;
			const auto& endpoint = c.side[i]->leaf->m_settings.m_endpoint;
			point.m_faceIndex[i] = uint32_t(hit.m_face[i]);
			out.m_shapes[i] = pair.m_shapes[i];
			out.m_preLinear[i] = a.linear;
			out.m_preAngular[i] = a.angular;
			out.m_impactPose[i] = ccdInterpolate(a.start,a.end,(c.time-a.base)/(1-a.base));
			if (a.entry->m_ccd.m_enableCcdMaxContactImpulse)
				limit = btMin(limit,endpoint.m_maxContactImpulse);
			scale[i] = endpoint.m_inverseMassScale;
			if (settings) scale[i] *= settings->m_endpoints[c.choice->m_objects[0] == a.object ? 0 : 1].m_inverseMassScale;
		}
		if (scene.m_callbacks && (pair.m_flags & BT_PHYSX_SCENE_MODIFY))
			scene.m_callbacks->modifyCcdContact(pair.m_shapes[0],pair.m_shapes[1],point);
		if (!point.m_hasMaxImpulse) point.m_maxImpulse = limit;
		const auto& m = point.m_material;
		if (!btConstraintVectorFinite(point.m_position) || !btConstraintVectorFinite(point.m_normal) ||
			btFabs(point.m_normal.length2()-1)>btScalar(1e-3) || !(point.m_maxImpulse>=0 && point.m_maxImpulse<=FLT_MAX) ||
			!(m.m_staticFriction>=0 && m.m_staticFriction<=FLT_MAX && m.m_dynamicFriction>=0 && m.m_dynamicFriction<=FLT_MAX) ||
			!(m.m_restitution>=-FLT_MAX && m.m_restitution<=1) || !btConstraintScalarFinite(scale[0]+scale[1]))
		{
			scene.error("invalid CCD contact modification");
			return false;
		}
		return true;
	}

	void report(Candidate& c, btPhysXCcdContact& hit)
	{
		auto& pair = *c.pair;
		const bool found = !pair.m_touch;
		pair.m_first = pair.m_last = false;
		if (found && scene.reportsTouch(pair.m_flags)) scene.changeTouchCount(pair,true);
		pair.m_touch = true;
		for (int i=0; i<2; ++i)
		{
			hit.m_postLinear[i] = c.side[i]->actor->linear;
			hit.m_postAngular[i] = c.side[i]->actor->angular;
		}
		scene.m_ccdContacts.push_back(hit);
		const bool notifyFound = found && (pair.m_flags & BT_PHYSX_SCENE_NOTIFY_FOUND);
		// managerNewTouch requires FOUND. Only sendCCDRetouch uses CCD alone.
		if (!scene.reportsTouch(pair.m_flags) || (found ? !notifyFound : !(pair.m_flags & BT_PHYSX_SCENE_NOTIFY_CCD))) return;
		auto event = scene.makeEvent(pair,notifyFound ? BT_PHYSX_SCENE_TOUCH_FOUND : BT_PHYSX_SCENE_TOUCH_CCD,1);
		event.m_ccdContact = scene.m_ccdContacts.size()-1;
		event.m_contactPass = hit.m_pass+1;
		event.m_eventFlags |= BT_PHYSX_SCENE_NOTIFY_CCD;
		event.m_frame = nullptr;
		event.m_manifold = nullptr;
		event.m_extraData |= pair.m_flags & BT_PHYSX_SCENE_POST_SOLVER_VELOCITY;
		for (int i=0; i<2; ++i)
		{
			if (event.m_extraData & BT_PHYSX_SCENE_CONTACT_EVENT_POSE)
			{
				event.m_eventPose[i] = hit.m_impactPose[i];
				event.m_actorPose[i] = hit.m_impactPose[i]*c.side[i]->actor->entry->m_actorToCom.inverse();
			}
			if (event.m_extraData & BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY) event.m_preLinear[i] = hit.m_preLinear[i];
			if (event.m_extraData & BT_PHYSX_SCENE_POST_SOLVER_VELOCITY) event.m_postLinear[i] = hit.m_postLinear[i];
			if (event.m_extraData & BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY) event.m_preAngular[i] = hit.m_preAngular[i];
			if (event.m_extraData & BT_PHYSX_SCENE_POST_SOLVER_VELOCITY) event.m_postAngular[i] = hit.m_postAngular[i];
		}
		scene.appendReport(event);
	}

	bool impact(Candidate& c)
	{
		Actor& a = *c.side[0]->actor;
		Actor& b = *c.side[1]->actor;
		const bool first = !a.done && !b.done;
		btPhysXCcdContact hit;
		btScalar scale[2];
		if (!prepare(c,hit,scale)) return false;
		int response0, response1;
		routing.contactDominance(*a.object,*b.object,response0,response1);
		scale[0] *= response0;
		scale[1] *= response1;
		const auto& point = hit.m_point;
		const auto& n = point.m_normal;
		const btScalar mass = inverseMass(a,n)*scale[0]+inverseMass(b,n)*scale[1];
		if (!routing.m_status.isOk()) return false;
		if (mass>0 && point.m_maxImpulse>0 && (c.pair->m_flags & BT_PHYSX_SCENE_SOLVE) &&
			scene.dispatcher().needsResponse(a.object,b.object))
		{
			const auto& mat = point.m_material;
			const auto& ca = a.entry->m_ccd;
			const auto& cb = b.entry->m_ccd;
			const auto velocity = [](const Proxy& side)
			{
				const auto& actor = *side.actor;
				return actor.linear+actor.angular.cross(actor.end.getBasis()*side.leaf->m_localPose.getOrigin());
			};
			const btVector3 rel = velocity(*c.side[0])-velocity(*c.side[1]);
			const btScalar closing = rel.dot(n);
			const btScalar bias = closing - 10*c.hit.m_penetration;
			// PxsCCDPair::sweepAdvanceToToi uses linear impulses, with optional
			// Coulomb friction and no torque at the swept witness point.
			if (first && bias < btScalar(-1e-6))
			{
				hit.m_normalImpulse = btClamped(-(1+mat.m_restitution)*bias/mass,btScalar(0),point.m_maxImpulse);
				if (hit.m_normalImpulse>0 && (ca.m_enableCcdFriction || cb.m_enableCcdFriction))
				{
					const btVector3 tangent = rel-n*closing;
					const btScalar speed = tangent.length();
					if (speed>0)
					{
						const btScalar stop = speed/mass;
						const btScalar friction = stop <= hit.m_normalImpulse*mat.m_staticFriction ?
							stop : hit.m_normalImpulse*mat.m_dynamicFriction;
						hit.m_frictionImpulse = tangent*(-friction/speed);
					}
				}
			}
			if (first && !c.time && a.left==1 && b.left==1)
			{
				const btScalar advance = btMin(a.moving ? ca.m_minAdvanceCoefficient : btScalar(1),
					b.moving ? cb.m_minAdvanceCoefficient : btScalar(1));
				const btScalar fast = btMin(a.moving ? c.side[0]->leaf->m_geometry.ccdThreshold() : btScalar(FLT_MAX),
					b.moving ? c.side[1]->leaf->m_geometry.ccdThreshold() : btScalar(FLT_MAX));
				hit.m_advance = btMin(btScalar(1),advance*fast/c.hit.m_linearMotion);
			}
			hit.m_clipped = pass == config.m_ccdMaxPasses-1;
			hit.m_responded = true;
			const btVector3 impulse = n*hit.m_normalImpulse+hit.m_frictionImpulse;
			advance(a, impulse*scale[0],c.time,hit.m_advance,hit.m_clipped);
			if (routing.m_status.isOk()) advance(b,-impulse*scale[1],c.time,hit.m_advance,hit.m_clipped);
			if (!routing.m_status.isOk()) return false;
		}
		if (first) report(c,hit);
		return hit.m_responded;
	}

	bool runPass()
	{
		bool advanced = false;
		while (routing.m_status.isOk())
		{
			Candidate* next = nullptr;
			for (auto& c : pairs)
			{
				if (c.processed || c.time>=1 || (next && c.time>=next->time)) continue;
				const auto& a = *c.side[0]->actor;
				const auto& b = *c.side[1]->actor;
				if ((!a.moving || a.done) && (!b.moving || b.done)) continue;
				next = &c;
			}
			if (!next) break;
			next->processed = true;
			if (!impact(*next)) continue;
			advanced = true;
			if (config.m_disableCcdResweep) continue;
			for (auto& c : pairs)
			{
				if (c.processed) continue;
				const auto& a = *c.side[0]->actor;
				const auto& b = *c.side[1]->actor;
				if (!a.moving || !b.moving || a.done==b.done) continue;
				const Actor* changed = a.done ? &a : &b;
				if (changed!=next->side[0]->actor && changed!=next->side[1]->actor) continue;
				++scene.m_statistics.m_ccdResweeps;
				query(c,next->time);
			}
		}
		return advanced;
	}

	void run()
	{
		collect();
		for (; pass<config.m_ccdMaxPasses && routing.m_status.isOk(); ++pass)
		{
			if (!bounds()) break;
			++scene.m_statistics.m_ccdPasses;
			candidates();
			if (!runPass()) break;
			for (auto& a : actors)
				if (!a.done) a.start = a.end;
		}
	}
};

void btPhysXContactRouting::Scene::solveCcd(btScalar dt)
{
	Sweep sweep(*this,dt);
	sweep.run();
}
