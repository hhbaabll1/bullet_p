// D6Adapter special-contact-v2 private derivative
#include "special.hpp"
/* Shared activation and unconstrained motion for the two integration worlds. */
#include "btPhysXConstraintLifecycle.h"
#include "btPhysXTgsDynamicsWorld.h"
#include "btPhysXTgsBody.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraint.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"

namespace
{
const btCollisionObject* multiEndpoint(btMultiBodyConstraint& c, int slot)
{
	btMultiBody* view = slot ? c.getMultiBodyB() : c.getMultiBodyA();
	if (!view) return c.getRuntimeRigidEndpoint(slot);
	const int link = slot ? c.getLinkB() : c.getLinkA();
	if (link < -1 || link >= view->getNumLinks()) return 0;
	return link < 0 ? view->getBaseCollider() : view->getLinkCollider(link);
}

bool drives(const btCollisionObject* object)
{
	if (!object) return false;
	if (object->isKinematicObject())
	{
		const btRigidBody* body = btRigidBody::upcast(object);
		return body && (!body->getLinearVelocity().isZero() || !body->getAngularVelocity().isZero());
	}
	return !object->isStaticObject() && object->isActive();
}
}

bool btPhysXConstraintLifecycle::simulated(const btTypedConstraint& c)
{
	return !c.getRigidBodyA().isPhysXSimulationDisabled() && !c.getRigidBodyB().isPhysXSimulationDisabled();
}

bool btPhysXConstraintLifecycle::isConstraintInSimulation(const btTypedConstraint& joint) const
{
	return contains(joint) && simulated(joint) && !joint.isPhysXBroken();
}

// Sleep/wake are post-sync notifications. The activation serial preserves
// the final transition even if user code changed state twice between steps.
bool btPhysXConstraintLifecycle::sleeping(const btRigidBody& b)
{
	if (b.isKinematicObject()) return b.m_physXKinematicPhase==0;
	return b.m_physXRuntime.enabled() ? b.m_physXRuntime.m_sleeping : !b.isActive();
}

void btPhysXConstraintLifecycle::observe(btRigidBody& body)
{
	body.m_physXEventKnown=true;
	body.m_physXLastSleeping=sleeping(body);
	body.m_physXLastTransition=body.m_physXRuntime.m_sleepTransitions;
}

btConstraintStatus btPhysXConstraintLifecycle::setActorEventListener(btPhysXActorEventListener* listener)
{
	auto& routing=m_rigid ? m_rigid->getContactRouting() : m_art->getContactRouting();
	if (busy() || routing.sceneBusy())
		return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"change actor listener between steps");
	// ScScene does not enqueue transitions when there is no listener.
	if (!m_actorListener && listener)
		for (int i=0; i<m_world.getNumCollisionObjects(); ++i)
			if (auto* b=btRigidBody::upcast(m_world.getCollisionObjectArray()[i]))
				if (!b->isPhysXSimulationDisabled()) observe(*b);
	m_actorListener=listener;
	return btConstraintStatus();
}

btConstraintStatus btPhysXConstraintLifecycle::setActorNotificationFlags(btPhysXActorTarget t, unsigned flags)
{
	auto& routing=m_rigid ? m_rigid->getContactRouting() : m_art->getContactRouting();
	if (busy() || routing.sceneBusy() ||
		(flags & ~(BT_PHYSX_SEND_SLEEP_NOTIFIES | BT_PHYSX_ENABLE_POSE_INTEGRATION_PREVIEW)))
		return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid actor flags or active simulation");
	if (t.body)
	{
		if (!routing.contains(*t.body) || (t.body->isStaticObject() && !t.body->isKinematicObject()))
			return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"expected a registered dynamic or kinematic actor");
		t.body->m_physXNotifyFlags=flags;
	}
	else
	{
		if (!m_art || !m_art->getLinkCollider(*t.tree,t.link))
			return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"expected a registered link");
		for (int i=0; i<m_linkNotifications.size(); ++i)
			if (m_linkNotifications[i].tree==t.tree && m_linkNotifications[i].link==t.link)
			{
				if (flags) m_linkNotifications[i].flags=flags;
				else m_linkNotifications.removeAtIndex(i);
				return btConstraintStatus();
			}
		if (flags) m_linkNotifications.push_back(LinkNotification{t.tree,t.link,flags});
	}
	return btConstraintStatus();
}

unsigned btPhysXConstraintLifecycle::getActorNotificationFlags(btPhysXActorTarget t) const
{
	if (t.body)
	{
		const auto& routing=m_rigid ? m_rigid->getContactRouting() : m_art->getContactRouting();
		return routing.contains(*t.body) ? t.body->m_physXNotifyFlags : 0;
	}
	if (!m_art || !m_art->getLinkCollider(*t.tree,t.link)) return 0;
	for (int i=0; i<m_linkNotifications.size(); ++i)
		if (m_linkNotifications[i].tree==t.tree && m_linkNotifications[i].link==t.link)
			return m_linkNotifications[i].flags;
	return 0;
}

void btPhysXConstraintLifecycle::forgetTree(const btPhysXArticulation& tree)
{
	for (int i=m_linkNotifications.size()-1; i>=0; --i)
		if (m_linkNotifications[i].tree==&tree) m_linkNotifications.removeAtIndex(i);
}

void btPhysXConstraintLifecycle::collectActorEvents()
{
	if (!m_actorListener) return;
	auto& routing=m_rigid ? m_rigid->getContactRouting() : m_art->getContactRouting();
	for (int i=0; i<m_world.getNumCollisionObjects(); ++i)
	{
		auto* b=btRigidBody::upcast(m_world.getCollisionObjectArray()[i]);
		if (!b || b->isPhysXSimulationDisabled() || (b->isStaticObject() && !b->isKinematicObject())) continue;
		const bool asleep=sleeping(*b);
		const bool changed=!b->m_physXEventKnown || b->m_physXLastSleeping!=asleep ||
			b->m_physXLastTransition!=b->m_physXRuntime.m_sleepTransitions;
		// Kinematics leave the active list during fetch, after the final
		// onAdvance of their settling phase (ScPipeline / ScKinematics).
		const bool settling=b->isKinematicObject() && asleep && b->m_physXEventKnown && !b->m_physXLastSleeping;
		observe(*b);
		const bool notify=changed && (b->m_physXNotifyFlags & BT_PHYSX_SEND_SLEEP_NOTIFIES);
		const bool preview=(!asleep || settling) && !b->m_physXRuntime.m_frozen &&
			(b->m_physXNotifyFlags & BT_PHYSX_ENABLE_POSE_INTEGRATION_PREVIEW);
		if (!notify && !preview) continue;
		btTransform pose=b->getCenterOfMassTransform();
		if (const auto* frame=routing.m_reportActorFrames.find(btHashPtr(b))) pose=pose*frame->inverse();
		const btPhysXActorEvent e={b,nullptr,-1,m_substep-1,pose};
		if (preview) m_advance.push_back(e);
		if (notify) (asleep ? m_sleep : m_wake).push_back(e);
	}
	// ScBodySim excludes links from wake/sleep lists, but active links
	// participate in the same actor-space pose preview as dynamic bodies.
	for (int i=0; i<m_linkNotifications.size(); ++i)
	{
		const auto& t=m_linkNotifications[i];
		if (!(t.flags & BT_PHYSX_ENABLE_POSE_INTEGRATION_PREVIEW) || t.tree->isSleeping() ||
			!m_art->getLinkCollider(*t.tree,t.link)) continue;
		const auto* state=t.tree->getLinkState(t.link);
		m_advance.push_back(btPhysXActorEvent{nullptr,t.tree,t.link,m_substep-1,state->m_actorWorld});
	}
	if (m_advance.size()) m_actorListener->onAdvance(&m_advance[0],m_advance.size());
}

void btPhysXConstraintLifecycle::dispatchSleepWake()
{
	if (!m_actorListener) return;
	if (m_sleep.size()) m_actorListener->onSleep(&m_sleep[0],m_sleep.size());
	if (m_wake.size()) m_actorListener->onWake(&m_wake[0],m_wake.size());
}

void btPhysXConstraintLifecycle::selectSimulated(bool restore)
{
	auto& constraints=m_art ? m_art->m_constraints : m_rigid->m_constraints;
	auto& bodies=m_world.getNonStaticRigidBodies();
	if (restore)
	{
		constraints=m_registeredConstraints;
		bodies=m_registeredBodies;
		m_registeredConstraints.resize(0);
		m_registeredBodies.resize(0);
		if (m_art)
		{
			m_art->m_multiBodyConstraints=m_registeredMulti;
			m_art->m_joints=m_art->m_registeredJoints;
			m_registeredMulti.resize(0);
			m_art->m_registeredJoints.resize(0);
		}
		return;
	}
	m_registeredConstraints=constraints;
	int n=0;
	for (int i=0; i<constraints.size(); ++i)
		if (simulated(*constraints[i])) constraints[n++]=constraints[i];
	constraints.resize(n);
	m_registeredBodies=bodies;
	n=0;
	for (int i=0; i<bodies.size(); ++i)
		if (!bodies[i]->isPhysXSimulationDisabled()) bodies[n++]=bodies[i];
	bodies.resize(n);
	if (!m_art) return;
	auto& multi=m_art->m_multiBodyConstraints;
	m_registeredMulti=multi;
	n=0;
	for (int i=0; i<multi.size(); ++i)
	{
		auto* a=multi[i]->getRuntimeRigidEndpoint(0);
		auto* b=multi[i]->getRuntimeRigidEndpoint(1);
		if ((a && a->isPhysXSimulationDisabled()) || (b && b->isPhysXSimulationDisabled())) continue;
		multi[n++]=multi[i];
	}
	multi.resize(n);
	auto& joints=m_art->m_joints;
	m_art->m_registeredJoints=joints;
	n=0;
	for (int i=0; i<joints.size(); ++i)
		if (simulated(*m_art->tgsConstraintAt(i))) joints[n++]=joints[i];
	joints.resize(n);
}

void btPhysXConstraintLifecycle::wakeTouching(const btCollisionObject* object)
{
	if (!object || object->getActivationState()==DISABLE_SIMULATION) return;
	if (const auto* rigid=btRigidBody::upcast(object))
	{
		if (rigid->isStaticOrKinematicObject()) return;
		auto& b=*const_cast<btRigidBody*>(rigid);
		if (b.getPhysXRuntime().enabled()) b.wakeUpPhysX();
		else b.activate(true);
	}
	else if (m_art)
	{
		int link=-1;
		const btAlignedObjectArray<btScalar>* armature=nullptr;
		if (auto* tree=m_art->ccdTree(*object,link,armature))
			if (tree->wakeUp().isOk()) m_art->syncRuntime(*m_art->find(*tree));
	}
}

btConstraintStatus btPhysXConstraintLifecycle::setSimulationDisabled(btRigidBody& b, bool disabled)
{
	auto& routing=m_rigid ? m_rigid->getContactRouting() : m_art->getContactRouting();
	if (busy() || routing.sceneBusy() || !routing.contains(b) || !b.getBroadphaseHandle())
		return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"expected a registered rigid actor between steps");
	if (b.m_physXSimulationDisabled==disabled) return btConstraintStatus();

	m_changing=true;
	if (disabled)
	{
		// Only actual contacts from the last step count as lost touches.
		btDispatcher& dispatcher=*m_world.getDispatcher();
		for (int i=0; i<dispatcher.getNumManifolds(); ++i)
		{
			btPersistentManifold& m=*dispatcher.getManifoldByIndexInternal(i);
			if (!m.getNumContacts() || !m.getBody0()->hasContactResponse() || !m.getBody1()->hasContactResponse()) continue;
			if (m.getBody0()==&b) wakeTouching(m.getBody1());
			if (m.getBody1()==&b) wakeTouching(m.getBody0());
		}
		routing.suspendActor(b,*this);
		b.m_physXEventKnown=false;
		b.m_physXRuntime.sleep();
		b.m_physXForces.consume(true);
		b.clearForces();
		b.m_physXKinematicTarget.resize(0);
		b.m_physXKinematicPhase=0;
		b.m_physXPreviousLinear.setZero();
		b.m_physXPreviousAngular.setZero();
		b.m_linearVelocity.setZero();
		b.m_angularVelocity.setZero();
		b.m_pushVelocity.setZero();
		b.m_turnVelocity.setZero();
		b.m_deltaLinearVelocity.setZero();
		b.m_deltaAngularVelocity.setZero();
		b.setInterpolationLinearVelocity(b.m_linearVelocity);
		b.setInterpolationAngularVelocity(b.m_angularVelocity);
		b.setInterpolationWorldTransform(b.getCenterOfMassTransform());
		b.m_physXHadNoResponse=!b.hasContactResponse();
		b.setCollisionFlags(b.getCollisionFlags() | btCollisionObject::CF_NO_CONTACT_RESPONSE);
		b.m_physXSimulationDisabled=true;
		b.m_checkCollideWith=1;
		b.forceActivationState(DISABLE_SIMULATION);
	}
	else
	{
		b.m_physXSimulationDisabled=false;
		b.m_checkCollideWith=b.getNumObjectsWithoutCollision()!=0;
		if (!b.m_physXHadNoResponse)
			b.setCollisionFlags(b.getCollisionFlags() & ~btCollisionObject::CF_NO_CONTACT_RESPONSE);
		b.setInterpolationWorldTransform(b.getCenterOfMassTransform());
		b.forceActivationState(ISLAND_SLEEPING);
	}
	// Preserve proxy identity, query filters and user ownership of shapes.
	m_world.getPairCache()->cleanProxyFromPairs(b.getBroadphaseHandle(),m_world.getDispatcher());
	m_world.updateSingleAabb(&b);
	m_changing=false;
	return btConstraintStatus();
}

bool btPhysXForceState::valid() const
{
	return btConstraintVectorFinite(m_linear) && btConstraintVectorFinite(m_angular) &&
		btConstraintVectorFinite(m_linearStep) && btConstraintVectorFinite(m_angularStep) &&
		(m_accelerationDirty || (m_linear.isZero() && m_angular.isZero()));
}

const btPhysXForceState* btPhysXConstraintLifecycle::getForceState(btPhysXForceTarget t) const
{
	if (t.body)
	{
		const int i = t.body->getWorldArrayIndex();
		if (i < 0 || i >= m_world.getNumCollisionObjects() || m_world.getCollisionObjectArray()[i]!=t.body ||
			t.body->isStaticOrKinematicObject() || t.body->getActivationState()==DISABLE_SIMULATION) return nullptr;
		return &t.body->m_physXForces;
	}
	if (!m_art || !t.tree->getLink(t.link) || !m_art->getLinkCollider(*t.tree,t.link)) return nullptr;
	static const btPhysXForceState empty;
	return t.tree->m_linkLoads.size() ? &t.tree->m_linkLoads[t.link] : &empty;
}

btConstraintStatus btPhysXConstraintLifecycle::changeLoad(btPhysXForceTarget t, LoadOp op,
	const btVector3* force, const btVector3* torque, btPhysXForceMode::Enum mode, bool flag)
{
	using Mode = btPhysXForceMode;
	const auto* old = getForceState(t);
	if (busy() || !old || (m_rigid ? m_rigid->getContactRouting() : m_art->getContactRouting()).sceneBusy())
		return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"loads require a registered dynamic actor between steps");
	const bool impulse = mode==Mode::eIMPULSE || mode==Mode::eVELOCITY_CHANGE;
	if (unsigned(mode)>unsigned(Mode::eACCELERATION) || (impulse && t.tree) ||
		(force && !btConstraintVectorFinite(*force)) || (torque && !btConstraintVectorFinite(*torque)))
		return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid force mode, endpoint or vector");
	btPhysXForceState next = *old;
	if (op==Retain) next.m_retain=flag;
	else
	{
		const bool physical = mode==Mode::eFORCE || mode==Mode::eIMPULSE;
		// setSpatialForce replaces accelerations. Both impulsive modes
		// use scAddSpatialVelocity even for setForceAndTorque.
		const bool add = op==Add || (impulse && op==Set);
		if (force)
		{
			auto& dst = impulse ? next.m_linearStep : next.m_linear;
			const btScalar inv = !physical ? 1 : t.body ? t.body->getInvMass() : 1/t.tree->getLink(t.link)->m_mass;
			const btVector3 value = *force * inv;
			dst = add ? dst+value : value;
		}
		if (torque)
		{
			auto& dst = impulse ? next.m_angularStep : next.m_angular;
			btVector3 value = *torque;
			if (physical)
			{
				if (t.body) value = t.body->getInvInertiaTensorWorld()*value;
				else
				{
					const auto& basis = t.tree->getLinkState(t.link)->m_comWorld.getBasis();
					value = basis*((basis.transpose()*value)/t.tree->getLink(t.link)->m_inertia);
				}
			}
			dst = add ? dst+value : value;
		}
		if (!impulse) next.m_accelerationDirty=true;
	}
	if (!next.valid()) return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"load conversion overflow");
	const bool nonzero = (force && !force->isZero()) || (torque && !torque->isZero());
	const bool wake = (op==Set || op==Add) && (nonzero || flag);
	if (t.body)
	{
		t.body->m_physXForces=next;
		if (wake)
		{
			t.body->m_physXRuntime.wake(flag);
			if (t.body->m_physXRuntime.enabled()) t.body->forceActivationState(DISABLE_DEACTIVATION);
			else t.body->activate(true);
		}
	}
	else
	{
		auto& tree=*t.tree;
		tree.m_linkLoads.resize(tree.getLinkCount());
		tree.m_linkLoads[t.link]=next;
		++tree.m_stateVersion;
		if (wake) tree.autoWake(flag,nonzero);
	}
	return btConstraintStatus();
}

btConstraintStatus btPhysXConstraintLifecycle::addForce(btPhysXForceTarget t, const btVector3& f, btPhysXForceMode::Enum mode, bool wake)
{
	return changeLoad(t,Add,&f,nullptr,mode,wake);
}
btConstraintStatus btPhysXConstraintLifecycle::addTorque(btPhysXForceTarget t, const btVector3& v, btPhysXForceMode::Enum mode, bool wake)
{
	return changeLoad(t,Add,nullptr,&v,mode,wake);
}
btConstraintStatus btPhysXConstraintLifecycle::setForceAndTorque(btPhysXForceTarget t, const btVector3& f, const btVector3& v, btPhysXForceMode::Enum mode)
{
	return changeLoad(t,Set,&f,&v,mode,true);
}
btConstraintStatus btPhysXConstraintLifecycle::clearForce(btPhysXForceTarget t, btPhysXForceMode::Enum mode)
{
	const btVector3 zero(0,0,0);
	return changeLoad(t,Clear,&zero,nullptr,mode,false);
}
btConstraintStatus btPhysXConstraintLifecycle::clearTorque(btPhysXForceTarget t, btPhysXForceMode::Enum mode)
{
	const btVector3 zero(0,0,0);
	return changeLoad(t,Clear,nullptr,&zero,mode,false);
}
btConstraintStatus btPhysXConstraintLifecycle::setRetainAccelerations(btPhysXForceTarget t, bool enabled)
{
	return changeLoad(t,Retain,nullptr,nullptr,btPhysXForceMode::eFORCE,enabled);
}

int btPhysXConstraintLifecycle::runtimeIndex(const btCollisionObject* object, int& link) const
{
	link = 0;
	if (!object) return -1;
	const btMultiBodyLinkCollider* collider = btMultiBodyLinkCollider::upcast(object);
	if (collider) link = collider->m_link + 1;
	const int index = object->getWorldArrayIndex();
	if (index < 0 || index >= m_nodeByObject.size()) return -1;
	const int id = m_nodeByObject[index];
	if (id < 0 || link < 0 || link >= m_runtimeNodes[id].interactions.size()) return -1;
	return id;
}

int btPhysXConstraintLifecycle::root(int i)
{
	while (i != m_runtimeNodes[i].parent)
	{
		m_runtimeNodes[i].parent = m_runtimeNodes[m_runtimeNodes[i].parent].parent;
		i = m_runtimeNodes[i].parent;
	}
	return i;
}

void btPhysXConstraintLifecycle::connect(const btCollisionObject* a, const btCollisionObject* b)
{
	if (cpu().enabled()) cpu().connect(a,b);
	int links[2];
	const int index[] = {runtimeIndex(a,links[0]),runtimeIndex(b,links[1])};
	const btCollisionObject* objects[] = {a,b};
	for (int i = 0; i < 2; ++i)
	{
		if (index[i] < 0) continue;
		RuntimeNode& n = m_runtimeNodes[index[i]];
		++n.interactions[links[i]];
		if (index[1-i] < 0)
		{
			const btCollisionObject* other = objects[1-i];
			n.staticTouch |= !other || other->isStaticObject();
			n.driven |= drives(other);
		}
	}
	if (index[0] >= 0 && index[1] >= 0)
	{
		const int left = root(index[0]), right = root(index[1]);
		if (left != right) m_runtimeNodes[right].parent = left;
	}
}

void btPhysXConstraintLifecycle::beginRuntime(btScalar dt)
{
	m_runtimeDt = dt;
	for (int i = 0; i < m_runtimeBodies.size(); ++i)
	{
		btRigidBody* b = m_runtimeBodies[i];
		RuntimeNode node;
		node.body = b;
		node.state = &b->m_physXRuntime;
		node.start = b->getCenterOfMassTransform();
		node.interactions.push_back(0);
		if ((node.state->m_sleeping && (b->isActive() || !b->getLinearVelocity().isZero() ||
			!b->getAngularVelocity().isZero() || !b->getTotalForce().isZero() || !b->getTotalTorque().isZero())) ||
			(node.state->m_readyForSleep && (!b->getTotalForce().isZero() || !b->getTotalTorque().isZero() || b->m_physXForces.loaded())))
			node.state->wake();
		m_runtimeNodes.push_back(node);
	}
	if (m_art) m_art->collectRuntime();
	if (!m_runtimeNodes.size() && !cpu().enabled()) return;
	m_nodeByObject.resize(0);
	m_nodeByObject.resize(m_world.getNumCollisionObjects(),-1);
	for (int i = 0; i < m_runtimeNodes.size(); ++i)
	{
		const RuntimeNode& n = m_runtimeNodes[i];
		for (int j = 0; j < n.interactions.size(); ++j)
		{
			const btCollisionObject* object = n.body;
			if (n.view) object = j ? n.view->getLinkCollider(j-1) : n.view->getBaseCollider();
			if (object && object->getWorldArrayIndex() >= 0)
				m_nodeByObject[object->getWorldArrayIndex()] = i;
		}
	}
	refreshRuntime();
}

void btPhysXConstraintLifecycle::refreshRuntime()
{
	// Called before prediction and once more with this substep's new contacts.
	// A newly woken actor must receive gravity exactly once.
	if (!m_runtimeNodes.size() && !cpu().enabled()) return;
	if (cpu().enabled())
		for (int i=0; i<int(cpu().m_nodes.size()); ++i) cpu().m_nodes[i].parent=i;
	for (int i = 0; i < m_runtimeNodes.size(); ++i)
	{
		RuntimeNode& node = m_runtimeNodes[i];
		node.parent = i;
		node.staticTouch = node.driven = node.awake = false;
		for (int j = 0; j < node.interactions.size(); ++j) node.interactions[j] = 0;
	}
	for (int i = 0; i < count(); ++i)
	{
		btTypedConstraint* c = at(i);
		if (!c->isEnabled() || c->isPhysXBroken()) continue;
		if (c->getConstraintType() == PHYSX_CUSTOM_CONSTRAINT_TYPE &&
			(static_cast<btPhysXCustomConstraint*>(c)->getFlags() & BT_PX_DISABLE_CONSTRAINT)) continue;
		btTransform offset;
		btCollisionObject* a = resolve(&c->getRigidBodyA(),offset);
		btCollisionObject* b = resolve(&c->getRigidBodyB(),offset);
		connect(a,b);
	}
	if (m_art)
		for (int i = 0; i < m_art->getNumMultiBodyConstraints(); ++i)
		{
			btMultiBodyConstraint& c = *m_art->getMultiBodyConstraint(i);
			connect(multiEndpoint(c,0),multiEndpoint(c,1));
		}
	btDispatcher& dispatcher = *m_world.getDispatcher();
	for (int i = 0; i < dispatcher.getNumManifolds(); ++i)
	{
		btPersistentManifold& m = *dispatcher.getManifoldByIndexInternal(i);
		const btCollisionObject* a = m.getBody0();
		const btCollisionObject* b = m.getBody1();
		if (m.getNumContacts() && a->hasContactResponse() && b->hasContactResponse() &&
			a->checkCollideWith(b) && b->checkCollideWith(a)) connect(a,b);
	}
	for (int i = 0; i < m_runtimeNodes.size(); ++i)
	{
		RuntimeNode& group = m_runtimeNodes[root(i)];
		RuntimeNode& n = m_runtimeNodes[i];
		group.awake |= n.driven || (!n.state->m_sleeping && !n.state->m_readyForSleep);
		group.staticTouch |= n.staticTouch;
	}
	for (int i = 0; i < m_runtimeNodes.size(); ++i)
	{
		RuntimeNode& n = m_runtimeNodes[i];
		btPhysXRuntimeState& state = *n.state;
		if (state.m_readyForSleep && !m_runtimeNodes[root(i)].awake && !n.prepared)
		{
			if (n.body) n.body->putToSleepPhysX();
			else n.tree->putToSleep();
		}
		if (state.m_sleeping && m_runtimeNodes[root(i)].awake) state.wake(false);
		if (state.m_sleeping || !n.body || n.prepared) continue;
		btRigidBody& b = *n.body;
		b.forceActivationState(DISABLE_DEACTIVATION);
		n.force = b.getTotalForce();
		n.torque = b.getTotalTorque();
		n.flags = b.getFlags();
		const btPhysXMotionSettings& p = state.m_motion[0];
		const btPhysXTgsRigidBodySettings& tgs = b.getPhysXTgsRigidBodySettings();
		const btScalar maxLinear = tgs.m_maxLinearVelocity < 0 ? p.m_maxLinearVelocity : tgs.m_maxLinearVelocity;
		const btScalar maxAngular = tgs.m_maxAngularVelocity < 0 ? p.m_maxAngularVelocity : tgs.m_maxAngularVelocity;
		const btScalar dt = m_runtimeDt;
		const auto& load=b.m_physXForces;
		btVector3 linear = b.getLinearVelocity() + load.linearDelta(dt) + n.force * (dt*b.getInvMass());
		if (!p.m_disableGravity && !(n.flags & BT_DISABLE_WORLD_GRAVITY) && b.getInvMass() > 0)
			linear += b.getGravity() * (dt * state.m_accelerationScale);
		btVector3 baseAngular=b.getAngularVelocity();
        if(d6s::enabled(D6S_GYRO))
            baseAngular+=d6s::active->gyro(b,dt,m_world.getSolverInfo().m_maxGyroscopicForce);
        btVector3 angular = baseAngular + load.angularDelta(dt) + b.getInvInertiaTensorWorld()*n.torque*dt;
		if (cpu().enabled() && cpu().settings().m_externalForcesEveryIteration)
		{
			btVector3 acceleration = n.force*b.getInvMass();
			if (!p.m_disableGravity && !(n.flags & BT_DISABLE_WORLD_GRAVITY) && b.getInvMass()>0)
				acceleration += b.getGravity()*state.m_accelerationScale;
			cpu().defer(b,acceleration+load.linearDelta(dt)/dt,b.getInvInertiaTensorWorld()*n.torque+load.angularDelta(dt)/dt);
			linear=b.getLinearVelocity();
			angular=baseAngular;
		}
		linear *= btMax(btScalar(0),1 - p.m_linearDamping*dt);
		angular *= btMax(btScalar(0),1 - p.m_angularDamping*dt);
		b.setLinearVelocity(btPhysXTgsLimitVelocity(linear*btPhysXTgsAxisMask(b.getLinearFactor()),maxLinear));
		b.setAngularVelocity(btPhysXTgsLimitVelocity(angular*btPhysXTgsAxisMask(b.getAngularFactor()),maxAngular));
		b.clearForces();
		b.setFlags(n.flags & ~(BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT | BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD |
			BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY));
		n.prepared = true;
	}
	if (m_art) m_art->publishRuntime();
}

void btPhysXConstraintLifecycle::finishRuntime(bool success)
{
	if (!m_runtimeNodes.size()) return;
	const btScalar dt = m_runtimeDt;
	for (int i = 0; i < m_runtimeNodes.size(); ++i)
	{
		RuntimeNode& n = m_runtimeNodes[i];
		if (n.prepared)
		{
			n.body->m_totalForce += n.force;
			n.body->m_totalTorque += n.torque;
			n.body->setFlags(n.flags);
		}
		if (!success || n.state->m_sleeping) continue;
		RuntimeNode& group = m_runtimeNodes[root(i)];
		btPhysXRuntimeState& state = *n.state;
		if (n.tree) n.tree->updateRuntime(dt,&n.interactions);
		else
		{
			btRigidBody& b = *n.body;
			const btTransform& current = b.getCenterOfMassTransform();
			// A free body integrates a single velocity. Recovering it by subtracting
			// world positions loses bits at the sleep energy threshold (DyTGS).
			const bool uniform = !n.interactions[0] && !(cpu().enabled() && cpu().settings().m_externalForcesEveryIteration);
			const btVector3 motion = uniform ? b.getLinearVelocity() : (current.getOrigin()-n.start.getOrigin())/dt;
			btQuaternion delta = (current.getRotation()*n.start.getRotation().inverse()).normalized();
			if (delta.w() < 0) delta = -delta;
			const btScalar angle = delta.getAngleShortestPath();
			const btVector3 angular = !uniform && angle > SIMD_EPSILON ? delta.getAxis()*(angle/dt) : b.getAngularVelocity();
			const btVector3 local = current.getBasis().transpose()*angular;
			btVector3 inertia = b.getInvInertiaDiagLocal();
			for (int j = 0; j < 3; ++j) inertia[j] = inertia[j] > 0 ? 1/inertia[j] : 1;
			const bool original=state.m_settings.m_enableStabilization;
			if (cpu().enabled()) state.m_settings.m_enableStabilization=cpu().settings().m_enableStabilization;
			state.update(0,dt,motion,local,inertia,b.getInvMass(),n.interactions[0],true,group.staticTouch);
			state.finishUpdate();
			if (state.m_settings.m_enableStabilization && group.staticTouch && n.interactions[0] > 1 &&
				state.m_freezeTime < btScalar(1.5))
			{
				const btScalar scale = 1 - btScalar(.5)*dt;
				b.setLinearVelocity(b.getLinearVelocity()*scale);
				b.setAngularVelocity(b.getAngularVelocity()*scale);
			}
			state.m_settings.m_enableStabilization=original;
			if (state.m_frozen)
			{
				b.setCenterOfMassTransform(n.start);
				b.setInterpolationWorldTransform(n.start);
				m_world.updateSingleAabb(&b);
			}
		}
	}
	if (m_art) m_art->publishRuntime();
	m_runtimeNodes.resize(0);
}
