/* Scene-level constraint creation, rebinding and notifications. Bullet zlib license. */
#include "btPhysXConstraintLifecycle.h"
#include "btPhysXTgsDynamicsWorld.h"
#include "btPhysXTgsBody.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
#include "BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h"
#include <climits>

namespace
{
btConstraintStatus invalid(const char* text)
{
	return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,text);
}

btRigidBody* actor(btRigidBody* body)
{
	return body == &btTypedConstraint::getFixedBody() ? 0 : body;
}

btRigidBody& endpoint(btRigidBody* body)
{
	return body ? *body : btTypedConstraint::getFixedBody();
}

bool validPair(btRigidBody* a, btRigidBody* b)
{
	return a != b && ((a && (!a->isStaticObject() || a->isKinematicObject())) ||
		(b && (!b->isStaticObject() || b->isKinematicObject())));
}

bool validMasks(btRigidBody& body)
{
	return btPhysXTgsIsAxisMask(body.getLinearFactor()) && btPhysXTgsIsAxisMask(body.getAngularFactor());
}
}

btPhysXConstraintLifecycle::btPhysXConstraintLifecycle(btPhysXTgsDynamicsWorld& world)
	: m_world(world), m_rigid(&world), m_art(0), m_listener(0), m_running(false), m_changing(false), m_substep(0) {}

btPhysXConstraintLifecycle::btPhysXConstraintLifecycle(btPhysXArticulationDynamicsWorld& world)
	: m_world(world), m_rigid(0), m_art(&world), m_listener(0), m_running(false), m_changing(false), m_substep(0) {}

int btPhysXConstraintLifecycle::count() const
{
	return m_world.getNumConstraints() + (m_art ? m_art->getNumTgsConstraints() : 0);
}

btTypedConstraint* btPhysXConstraintLifecycle::at(int index) const
{
	const int n = m_world.getNumConstraints();
	return index < n ? m_world.getConstraint(index) : m_art->tgsConstraintAt(index-n);
}

bool btPhysXConstraintLifecycle::accepts(const btTypedConstraint* joint) const
{
	if (!joint || joint->getConstraintType() != PHYSX_CUSTOM_CONSTRAINT_TYPE) return true;
	const btPhysXCustomConstraint* custom = static_cast<const btPhysXCustomConstraint*>(joint);
	return &custom->getScene() == this && !contains(*custom);
}

bool btPhysXConstraintLifecycle::contains(const btTypedConstraint& joint) const
{
	for (int i = 0; i < count(); ++i) if (at(i) == &joint) return true;
	return false;
}

btPhysXCustomConstraint* btPhysXConstraintLifecycle::find(uint64_t id) const
{
	for (int i = 0; i < m_custom.size(); ++i) if (m_custom[i]->getId() == id) return m_custom[i];
	return 0;
}

btCollisionObject* btPhysXConstraintLifecycle::resolve(btRigidBody* body, btTransform& frame) const
{
	frame.setIdentity();
	if (!actor(body)) return 0;
	const int index = body->getWorldArrayIndex();
	if (index >= 0 && index < m_world.getNumCollisionObjects() &&
		m_world.getCollisionObjectArray()[index] == body) return body;
	return m_art ? m_art->resolveJointActor(body,frame) : 0;
}

btConstraintStatus btPhysXConstraintLifecycle::createConstraint(uint64_t id, btRigidBody* a, btRigidBody* b,
	btPhysXConstraintConnector& connector, const btPhysXConstraintShaderTable& shaders, unsigned size,
	btConstraintSolverBackend backend, btPhysXCustomConstraint*& out)
{
	out = 0;
	a = actor(a);
	b = actor(b);
	if (busy() || !id || !validPair(a,b) || !shaders.solverPrep || size > INT_MAX ||
		!btPhysXCustomConstraint::validFlags(shaders.flags) ||
		(backend != BT_CONSTRAINT_BACKEND_BULLET && backend != BT_CONSTRAINT_BACKEND_PHYSX_TGS))
		return invalid("invalid custom constraint description or active simulation");
	if (find(id)) return btConstraintStatus(BT_CONSTRAINT_DUPLICATE_ID,"duplicate custom constraint ID");
	btTransform frame;
	btRigidBody* bodies[] = {a,b};
	for (int i = 0; i < 2; ++i)
	{
		btRigidBody* body = bodies[i];
		if (!body) continue;
		btCollisionObject* object = resolve(body,frame);
		if (!object) return invalid("custom constraint endpoint is outside this world");
		if (object != body && backend != BT_CONSTRAINT_BACKEND_PHYSX_TGS)
			return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"link endpoints require the extended TGS backend");
		if (backend == BT_CONSTRAINT_BACKEND_PHYSX_TGS && !validMasks(*body))
			return invalid("TGS requires binary axis masks");
	}
	btPhysXCustomConstraint* c = new btPhysXCustomConstraint(*this,id,endpoint(a),endpoint(b),connector,shaders,size);
	btConstraintStatus status;
	if (m_art && backend == BT_CONSTRAINT_BACKEND_PHYSX_TGS) status = m_art->addTgsConstraint(*c);
	else
	{
		m_world.addConstraint(c);
		if (m_rigid) status = m_rigid->setConstraintBackend(c,backend);
	}
	if (!status.isOk())
	{
		if (contains(*c)) m_world.removeConstraint(c);
		delete c;
		return status;
	}
	m_custom.push_back(c);
	c->updateCollision(true);
	m_changing = true;
	connector.connectToConstraint(*c);
	m_changing = false;
	c->wakeEndpoints();
	out = c;
	return status;
}

btConstraintStatus btPhysXConstraintLifecycle::release(btPhysXCustomConstraint& c)
{
	if (busy() || c.m_inCallback || find(c.m_id) != &c) return invalid("cannot release a busy or foreign constraint");
	c.updateCollision(false);
	m_custom.remove(&c);
	m_world.removeConstraint(&c);
	m_changing = true;
	c.m_connector->onConstraintRelease();
	m_changing = false;
	delete &c;
	return btConstraintStatus();
}

void btPhysXConstraintLifecycle::shutdown()
{
	while (m_custom.size()) release(*m_custom[m_custom.size()-1]);
}

void btPhysXConstraintLifecycle::forgetting(btTypedConstraint* joint)
{
	m_suspendedCollisionRefs.remove(joint);
	for (int i = m_events.size()-1; i >= 0; --i)
		if (m_events[i].constraint == joint) m_events.removeAtIndex(i);
}

void btPhysXConstraintLifecycle::removeBody(btRigidBody* body)
{
	if (body)
	{
		body->m_physXEventKnown=false;
		body->m_physXPreviousLinear.setZero();
		body->m_physXPreviousAngular.setZero();
		body->m_physXForces.consume(true);
	}
	for (int i = m_custom.size()-1; i >= 0; --i)
	{
		btPhysXCustomConstraint& c = *m_custom[i];
		if (&c.getRigidBodyA() == body || &c.getRigidBodyB() == body) release(c);
	}
}

btConstraintStatus btPhysXConstraintLifecycle::rebind(btTypedConstraint& joint, btRigidBody* a, btRigidBody* b,
	const btTransform* frames, btPhysXOrdinaryJointFactory* factory)
{
	a = actor(a);
	b = actor(b);
	if (busy() || !contains(joint) || !joint.supportsPhysXRebinding() || !validPair(a,b) || joint.m_physXFactory != factory)
		return invalid("invalid endpoints, active simulation or wrong joint owner");
	if (joint.getConstraintType() == PHYSX_CUSTOM_CONSTRAINT_TYPE &&
		static_cast<btPhysXCustomConstraint&>(joint).m_inCallback) return invalid("connector is busy");
	btRigidBody* old[] = {&joint.getRigidBodyA(),&joint.getRigidBodyB()};
	btRigidBody* next[] = {&endpoint(a),&endpoint(b)};
	btTransform offsets[2];
	const bool suspended = m_suspendedCollisionRefs.findLinearSearch(&joint) < m_suspendedCollisionRefs.size();
	bool refs = false;
	for (int i = 0; i < old[0]->getNumConstraintRefs(); ++i)
		if (old[0]->getConstraintRef(i) == &joint) refs = true;
	const bool tgs = m_art ? m_art->jointIndex(&joint) >= 0 :
		m_rigid->getConstraintBackend(&joint) == BT_CONSTRAINT_BACKEND_PHYSX_TGS;
	for (int i = 0; i < 2; ++i)
	{
		btCollisionObject* object = resolve(next[i],offsets[i]);
		if (actor(next[i]) && !object) return invalid("unregistered or stale joint endpoint");
		if (object && object != next[i] && (!tgs || refs || suspended))
			return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"link endpoints require TGS without rigid-only collision refs");
		if (tgs && object && !validMasks(*next[i])) return invalid("TGS requires binary axis masks");
		if (frames) offsets[i] = frames[i];
		else if (object == next[i])
		{
			if (next[i] == old[0]) offsets[i] = joint.physXActorFrame(0);
			if (next[i] == old[1]) offsets[i] = joint.physXActorFrame(1);
		}
	}
	// A borrowed coordinate must still touch a coupling endpoint. Check all
	// dependencies before changing Bullet collision refs or the solver binding.
	int signs[2] = {0,0};
	for (int k = 0; k < count(); ++k)
	{
		btTypedConstraint* c = at(k);
		if (c->getConstraintType() != PHYSX_GEAR_CONSTRAINT_TYPE &&
			c->getConstraintType() != PHYSX_RACK_AND_PINION_CONSTRAINT_TYPE) continue;
		btPhysXCouplingConstraint& coupling = static_cast<btPhysXCouplingConstraint&>(*c);
		for (int i = 0; i < 2; ++i)
		{
			if (c == &joint && coupling.m_trees[i])
			{
				if (!m_art || !(signs[i] = m_art->coordinateSign(*coupling.m_trees[i],coupling.m_children[i],
					coupling.m_treeVersions[i],next[0],next[1])))
					return invalid("rebinding disconnects a tree coordinate");
			}
			btTypedConstraint* ref = coupling.m_references[i];
			if (!ref || (ref != &joint && c != &joint)) continue;
			btTypedConstraint* other = ref == &joint ? c : ref;
			if (&other->getRigidBodyA() != next[0] && &other->getRigidBodyA() != next[1] &&
				&other->getRigidBodyB() != next[0] && &other->getRigidBodyB() != next[1])
				return invalid("rebinding disconnects a coupling coordinate");
		}
	}
	if (refs) for (int i = 0; i < 2; ++i) old[i]->removeConstraintRef(&joint);
	for (int i = 0; i < 2; ++i)
	{
		old[i]->activate();
		joint.m_reboundActors[i] = next[i];
		next[i]->activate();
	}
	joint.m_physXTgsFeedback = btPhysXTgsFeedback();
	joint.internalSetAppliedImpulse(0);
	joint.onPhysXActorsChanged(a,b,offsets);
	if (m_art) m_art->rebindJoint(joint);
	for (int i = 0; i < 2; ++i)
		if (signs[i]) static_cast<btPhysXCouplingConstraint&>(joint).m_treeSigns[i] = signs[i];
	if (refs) for (int i = 0; i < 2; ++i) next[i]->addConstraintRef(&joint);
	// Rebinding a broken joint keeps its original collision policy for repair.
	forgetting(&joint);
	if (suspended) m_suspendedCollisionRefs.push_back(&joint);
	return btConstraintStatus();
}

btConstraintStatus btPhysXConstraintLifecycle::notifyComShift(btRigidBody& body, const btTransform& frame)
{
	btTransform offset;
	btConstraintLocalFrame check;
	check.m_transform = frame;
	if (busy() || !resolve(&body,offset) || !btPhysXOrdinaryRigidJoint::validFrame(check)) return invalid("invalid COM notification");
	(m_rigid ? m_rigid->getContactRouting() : m_art->getContactRouting()).setReportActorFrame(body,frame);
	m_changing = true;
	for (int i = 0; i < count(); ++i)
	{
		btTypedConstraint* c = at(i);
		if (!c->supportsPhysXRebinding()) continue;
		const int slot = &c->getRigidBodyA() == &body ? 0 : &c->getRigidBodyB() == &body ? 1 : -1;
		if (slot < 0) continue;
		c->bindPhysXTgsLinkFrame(slot,frame);
		if (c->getConstraintType() == PHYSX_CUSTOM_CONSTRAINT_TYPE)
		{
			btPhysXCustomConstraint* custom = static_cast<btPhysXCustomConstraint*>(c);
			custom->m_connector->onComShift(unsigned(slot));
			custom->m_dirty = true;
		}
	}
	m_changing = false;
	return btConstraintStatus();
}

btConstraintStatus btPhysXConstraintLifecycle::notifyOriginShift(const btVector3& shift)
{
	if (busy() || !btConstraintVectorFinite(shift)) return invalid("invalid origin notification");
	m_changing = true;
	for (int i = 0; i < count(); ++i) at(i)->onPhysXOriginShift(shift);
	m_changing = false;
	return btConstraintStatus();
}

btConstraintStatus btPhysXConstraintLifecycle::setSolverResidualReporting(bool enabled)
{
	if (busy()) return invalid("change residual reporting between simulations");
	m_reportResiduals = enabled;
	return btConstraintStatus();
}

btConstraintStatus btPhysXConstraintLifecycle::setBreakListener(btPhysXConstraintBreakListener* listener)
{
	if (busy()) return invalid("change listener between simulations");
	m_listener = listener;
	return btConstraintStatus();
}

btPhysXCpuScene& btPhysXConstraintLifecycle::cpu() const
{
	return (m_rigid ? m_rigid->getContactRouting() : m_art->getContactRouting()).m_cpu;
}
bool btPhysXConstraintLifecycle::isSolverResidualReportingEnabled() const
{
	return m_reportResiduals || (cpu().enabled() && cpu().settings().m_enableSolverResidualReporting);
}
void btPhysXConstraintLifecycle::beginSimulation()
{
	cpu().m_running = true;
	cpu().clear();
	m_running = true;
	(m_rigid ? m_rigid->getContactRouting() : m_art->getContactRouting()).resetSceneReports();
	m_status = btConstraintStatus();
	m_substep = 0;
	m_events.clear();
	m_runtimeBodies.resize(0);
	m_kinematics.resize(0);
	for (int i = 0; i < m_world.getNumCollisionObjects(); ++i)
	{
		btRigidBody* body = btRigidBody::upcast(m_world.getCollisionObjectArray()[i]);
		if (!body) continue;
		if (body->isPhysXSimulationDisabled())
		{
			m_filtered=true;
			body->m_checkCollideWith=1;
			body->forceActivationState(DISABLE_SIMULATION);
			continue;
		}
		if (body->isKinematicObject() && body->m_physXKinematicTarget.size())
			m_kinematics.push_back(body);
		else if (body->m_physXRuntime.enabled() && !body->isStaticOrKinematicObject())
			m_runtimeBodies.push_back(body);
		else if (!cpu().enabled() || body->isStaticOrKinematicObject()) continue;
		body->m_physXRuntimeManaged = true;
	}
	if (m_filtered) selectSimulated(false);
}

bool btPhysXConstraintLifecycle::beginSubstep(btScalar dt)
{
	m_firstBreak = m_events.size();
	m_advance.resize(0);
	m_sleep.resize(0);
	m_wake.resize(0);
	m_watched.clear();
	for (int i=m_suspendedCollisionRefs.size()-1; i>=0; --i)
	{
		btTypedConstraint* joint = m_suspendedCollisionRefs[i];
		if (!joint->isPhysXBroken())
		{
			joint->getRigidBodyA().addConstraintRef(joint);
			joint->getRigidBodyB().addConstraintRef(joint);
			m_suspendedCollisionRefs.removeAtIndex(i);
		}
	}
	m_runtimeNodes.resize(0);
	if (!m_status.isOk()) return false;
	for (int i = 0; i < count(); ++i)
	{
		btTypedConstraint* c = at(i);
		if (c->supportsPhysXRebinding() && !c->isPhysXBroken()) m_watched.push_back(c);
	}
	for (int i = 0; i < m_custom.size(); ++i)
	{
		btPhysXCustomConstraint& c = *m_custom[i];
		if (!simulated(c)) continue;
		if (!c.isValid()) m_status = invalid("custom constraint lost an endpoint");
		else
		{
			c.prepareRows();
			m_status = c.getStatus();
		}
		if (!m_status.isOk()) return false;
		c.m_preparedForStep = true;
	}
	for (int i = 0; i < m_custom.size(); ++i)
	{
		btPhysXCustomConstraint& c = *m_custom[i];
		if (!simulated(c) || c.isBroken()) continue;
		c.m_lastDt = dt;
		c.m_siIteration = -1;
		c.m_siResidual = btPhysXConstraintResidual();
		c.onPhysXTgsFeedback(btPhysXTgsFeedback());
	}
	for (int i = 0; i < m_kinematics.size(); ++i) m_kinematics[i]->preparePhysXKinematic(dt);
	// A force is pending until a real substep. CPU and runtime-managed
	// bodies consume it together with their own gravity and damping.
	for (int i=0; i<m_world.getNumCollisionObjects(); ++i)
	{
		auto* b=btRigidBody::upcast(m_world.getCollisionObjectArray()[i]);
		if (!b || !b->m_physXForces.loaded() || b->isStaticOrKinematicObject() ||
			b->getActivationState()==DISABLE_SIMULATION) continue;
		const auto& load=b->m_physXForces;
		const auto v=b->getLinearVelocity()+load.linearDelta(dt)*b->getLinearFactor();
		const auto w=b->getAngularVelocity()+load.angularDelta(dt)*b->getAngularFactor();
		if (!btConstraintVectorFinite(v) || !btConstraintVectorFinite(w))
		{
			m_status=invalid("force integration overflow");
			return false;
		}
		if (b->m_physXRuntime.enabled() || cpu().enabled()) continue;
		b->activate(true);
		b->setLinearVelocity(v);
		b->setAngularVelocity(w);
	}
	if (cpu().enabled()) cpu().begin(m_world,dt);
	beginRuntime(dt);
	return true;
}

void btPhysXConstraintLifecycle::endSubstep(bool success)
{
	if (success)
		for (int i=0; i<m_world.getNumCollisionObjects(); ++i)
			if (auto* b=btRigidBody::upcast(m_world.getCollisionObjectArray()[i]))
				b->m_physXForces.consume();
	finishRuntime(success);
	if (cpu().enabled()) cpu().finish(m_world,success);
	if (success)
		for (int i = 0; i < m_kinematics.size(); ++i)
		{
			m_kinematics[i]->finishPhysXKinematic();
			m_world.updateSingleAabb(m_kinematics[i]);
		}
	for (int i = 0; i < m_custom.size(); ++i) m_custom[i]->m_preparedForStep = false;
	if (!success) return;
	for (int i = m_watched.size()-1; i >= 0; --i)
	{
		btTypedConstraint* c = m_watched[i];
		if (!c->isPhysXBroken()) continue;
		btPhysXConstraintBreak event = {c,c,unsigned(c->getConstraintType()),c->m_physXFactoryId,m_substep,c->getPhysXTgsFeedback()};
		if (c->getConstraintType() == PHYSX_CUSTOM_CONSTRAINT_TYPE)
		{
			btPhysXCustomConstraint& custom = static_cast<btPhysXCustomConstraint&>(*c);
			custom.updateCollision(false);
			event.id = custom.getId();
		}
		else
		{
			// Only detach a suppression installed through addConstraint(...,true).
			// Other constraints and explicit ignore entries retain their own refs.
			auto& a = c->getRigidBodyA();
			for (int j=0; j<a.getNumConstraintRefs(); ++j)
				if (a.getConstraintRef(j)==c)
				{
					a.removeConstraintRef(c);
					c->getRigidBodyB().removeConstraintRef(c);
					m_suspendedCollisionRefs.push_back(c);
					break;
				}
		}
		m_events.push_back(event);
	}
	++m_substep;
}

void btPhysXConstraintLifecycle::dispatchBreaks()
{
	// ScConstraintBreakage resolves the external reference at notification.
	// Keep the public query cumulative across Bullet's fixed substeps.
	for (int i=m_firstBreak; i<m_events.size(); ++i)
	{
		auto& event = m_events[i];
		if (event.constraint->getConstraintType()==PHYSX_CUSTOM_CONSTRAINT_TYPE)
			event.externalReference = static_cast<btPhysXCustomConstraint*>(event.constraint)->getExternalReference(event.typeId);
		if (m_listener) m_listener->onConstraintBreak(&event,1);
	}
	m_firstBreak = m_events.size();
}

void btPhysXConstraintLifecycle::endSimulation()
{
	if (cpu().enabled())
		for (int i=0; i<m_world.getNumCollisionObjects(); ++i)
			if (btRigidBody* b=btRigidBody::upcast(m_world.getCollisionObjectArray()[i])) b->m_physXRuntimeManaged=false;
	cpu().m_running=false;
	for (int i = 0; i < m_kinematics.size(); ++i) m_kinematics[i]->m_physXRuntimeManaged = false;
	for (int i = 0; i < m_runtimeBodies.size(); ++i) m_runtimeBodies[i]->m_physXRuntimeManaged = false;
	if (m_filtered) selectSimulated(true);
	m_filtered=false;
	m_running = false;
}
