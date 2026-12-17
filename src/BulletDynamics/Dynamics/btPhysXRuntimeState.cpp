// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//  * Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//  * Neither the name of NVIDIA CORPORATION nor the names of its
//    contributors may be used to endorse or promote products derived
//    from this software without specific prior written permission.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS ''AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
// Copyright (c) 2008-2025 NVIDIA Corporation. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.
/* Runtime policies adapted from PhysX 5.6.1 DySleep and ScArticulationSim. */
#include "btPhysXRuntimeState.h"
#include "btRigidBody.h"
#include "LinearMath/btMotionState.h"
#include "btPhysXTgsBody.h"
#include "BulletDynamics/ConstraintSolver/btConstraintExtension.h"
#include "BulletDynamics/Featherstone/btPhysXArticulation.h"

namespace
{
bool nonnegative(btScalar s) { return btConstraintScalarFinite(s) && s >= 0; }
btConstraintStatus invalid(const char* reason) { return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, reason); }
bool validPose(const btTransform& pose)
{
	if (!btConstraintVectorFinite(pose.getOrigin())) return false;
	const btMatrix3x3& basis = pose.getBasis();
	for (int i = 0; i < 3; ++i)
	{
		if (!btConstraintVectorFinite(basis[i]) || btFabs(basis[i].length2()-1) > btScalar(1e-5)) return false;
		if (btFabs(basis[i].dot(basis[(i+1)%3])) > btScalar(1e-5)) return false;
	}
	return btFabs(basis.determinant()-1) <= btScalar(1e-5);
}
bool moving(const btPhysXArticulationState& state)
{
	if (!state.m_rootLinearVelocity.isZero() || !state.m_rootAngularVelocity.isZero()) return true;
	for (int i = 0; i < state.m_jointVelocity.size(); ++i)
		if (state.m_jointVelocity[i] != 0) return true;
	return false;
}
btScalar energy(const btVector3& linear, const btVector3& angular, const btVector3& inertia, btScalar invMass)
{
	return btScalar(.5) * (linear.length2() + (angular * angular).dot(inertia) * (invMass > 0 ? invMass : 1));
}
}

bool btPhysXRuntimeSettings::valid() const
{
	return nonnegative(m_sleepThreshold) && nonnegative(m_stabilizationThreshold) &&
		nonnegative(m_wakeCounterReset) && m_wakeCounterReset > 0;
}

bool btPhysXMotionSettings::valid() const
{
	return nonnegative(m_linearDamping) && nonnegative(m_angularDamping) &&
		nonnegative(m_maxLinearVelocity) && nonnegative(m_maxAngularVelocity);
}

bool btPhysXRuntimeState::valid(int count) const
{
	if (count < 1 || m_filters.size() != count || m_motion.size() != count || !m_settings.valid() ||
		!nonnegative(m_wakeCounter) || !nonnegative(m_freezeTime) || !nonnegative(m_accelerationScale) ||
		m_accelerationScale > 1 || ((m_sleeping || m_readyForSleep) && m_wakeCounter > 0) || (m_sleeping && m_readyForSleep)) return false;
	btScalar maximum = 0;
	for (int i = 0; i < count; ++i)
	{
		const btPhysXSleepFilter& f = m_filters[i];
		if (!m_motion[i].valid() || !nonnegative(f.m_wakeCounter) ||
			!btConstraintVectorFinite(f.m_linear) || !btConstraintVectorFinite(f.m_angular)) return false;
		maximum = btMax(maximum, f.m_wakeCounter);
	}
	return maximum == m_wakeCounter;
}

bool btPhysXRuntimeState::configure(int count, const btPhysXRuntimeSettings& settings, bool articulation, btScalar length)
{
	if (count <= 0 || !settings.valid() || !nonnegative(length) || length == 0 ||
		!btPhysXMotionSettings::link(length).valid()) return false;
	m_settings = settings;
	if (!settings.m_enableStabilization) { m_frozen = false; m_accelerationScale = 1; }
	if (!enabled())
	{
		m_filters.resize(count);
		m_motion.resize(count,articulation ? btPhysXMotionSettings::link(length) : btPhysXMotionSettings());
		setCounter(settings.m_wakeCounterReset);
	}
	return true;
}

bool btPhysXRuntimeState::setCounter(btScalar seconds)
{
	if (!enabled() || !nonnegative(seconds)) return false;
	m_readyForSleep = false;
	m_wakeCounter = seconds;
	for (int i = 0; i < m_filters.size(); ++i) m_filters[i].m_wakeCounter = seconds;
	if (seconds > 0 && m_sleeping)
	{
		++m_sleepTransitions;
		m_sleeping = false;
	}
	return true;
}

void btPhysXRuntimeState::wake(bool reset)
{
	if (!enabled()) return;
	if (m_sleeping) ++m_sleepTransitions;
	m_readyForSleep = m_sleeping = m_frozen = false;
	if (reset && m_wakeCounter < m_settings.m_wakeCounterReset) setCounter(m_settings.m_wakeCounterReset);
}

void btPhysXRuntimeState::sleep()
{
	if (!enabled()) return;
	for (int i = 0; i < m_filters.size(); ++i) m_filters[i] = btPhysXSleepFilter();
	m_wakeCounter = 0;
	if (!m_sleeping) ++m_sleepTransitions;
	m_sleeping = true;
	m_readyForSleep = false;
}

void btPhysXRuntimeState::update(int index, btScalar dt, const btVector3& linear, const btVector3& localAngular,
	const btVector3& inertia, btScalar invMass, int interactions, bool rigid, bool staticTouch)
{
	btPhysXSleepFilter& f = m_filters[index];
	const bool stabilize = rigid && m_settings.m_enableStabilization;
	const btScalar frame = energy(linear,localAngular,inertia,invMass);
	if (stabilize)
	{
		const btScalar factor = staticTouch ? btScalar(btMin(interactions,10)) : 0;
		const bool settled = frame < factor * m_settings.m_stabilizationThreshold;
		m_freezeTime = settled ? btMax(btScalar(0),m_freezeTime - dt) : btScalar(1.5);
		m_accelerationScale = staticTouch ? btMin(btScalar(1),m_accelerationScale + dt) : 1;
		if (settled && factor > 1) m_accelerationScale = btScalar(.75)*m_accelerationScale + btScalar(.025);
		m_frozen = settled && m_freezeTime == 0 && frame < btScalar(.25)*m_settings.m_stabilizationThreshold;
	}
	// Keep the source timer's float decrement and internal 0.4 s energy window,
	// even when an application uses another explicit wake-up reset interval.
	if (f.m_wakeCounter < btScalar(.2f) || f.m_wakeCounter < dt)
	{
		f.m_linear += linear;
		f.m_angular += localAngular;
		const btScalar accumulated = energy(f.m_linear,f.m_angular,inertia,invMass);
		const btScalar threshold = (interactions + 1)*m_settings.m_sleepThreshold;
		if ((!stabilize || frame >= m_settings.m_sleepThreshold) && accumulated >= threshold)
		{
			const btScalar factor = threshold == 0 ? 2 : btMin(accumulated/threshold,btScalar(2));
			f = btPhysXSleepFilter();
			f.m_wakeCounter = float(factor * btScalar(.2f) + dt * interactions);
			return;
		}
	}
	f.m_wakeCounter = btMax(0.f, float(f.m_wakeCounter) - float(dt));
}

void btPhysXRuntimeState::finishUpdate()
{
	m_wakeCounter = 0;
	for (int i = 0; i < m_filters.size(); ++i) m_wakeCounter = btMax(m_wakeCounter,m_filters[i].m_wakeCounter);
	// Zero is a readiness notification. Deactivation is committed before
	// integration on the next scene step, only if the entire island agrees.
	m_readyForSleep = m_wakeCounter == 0;
	if (m_readyForSleep)
		for (int i = 0; i < m_filters.size(); ++i) m_filters[i] = btPhysXSleepFilter();
	if (m_wakeCounter > 0 && m_filters.size() > 1)
		for (int i = 0; i < m_filters.size(); ++i)
			if (!m_filters[i].m_wakeCounter) m_filters[i].m_wakeCounter = btMin(m_wakeCounter,btScalar(1e-6));
}

bool btRigidBody::setPhysXRuntimeSettings(const btPhysXRuntimeSettings& settings)
{
	if (m_physXSimulationDisabled) return false;
	if (isStaticOrKinematicObject() || !btPhysXTgsIsAxisMask(getLinearFactor()) ||
		!btPhysXTgsIsAxisMask(getAngularFactor()) || !m_physXRuntime.configure(1,settings,false)) return false;
	forceActivationState(m_physXRuntime.m_sleeping ? ISLAND_SLEEPING : DISABLE_DEACTIVATION);
	return true;
}

bool btRigidBody::setPhysXMotionSettings(const btPhysXMotionSettings& settings)
{
	if (!m_physXRuntime.enabled() || !settings.valid()) return false;
	m_physXRuntime.m_motion[0] = settings;
	return true;
}

bool btRigidBody::setPhysXWakeCounter(btScalar seconds)
{
	if (m_physXSimulationDisabled) return false;
	if (!m_physXRuntime.setCounter(seconds)) return false;
	if (seconds > 0) forceActivationState(DISABLE_DEACTIVATION);
	return true;
}

bool btRigidBody::wakeUpPhysX()
{
	if (m_physXSimulationDisabled) return false;
	if (!m_physXRuntime.enabled()) return false;
	m_physXRuntime.wake();
	forceActivationState(DISABLE_DEACTIVATION);
	return true;
}

bool btRigidBody::putToSleepPhysX()
{
	if (m_physXSimulationDisabled) return false;
	if (!m_physXRuntime.enabled()) return false;
	m_physXRuntime.sleep();
	m_physXForces.consume(true);
	setLinearVelocity(btVector3(0,0,0));
	setAngularVelocity(btVector3(0,0,0));
	clearForces();
	setInterpolationLinearVelocity(m_linearVelocity);
	setInterpolationAngularVelocity(m_angularVelocity);
	setInterpolationWorldTransform(getCenterOfMassTransform());
	forceActivationState(ISLAND_SLEEPING);
	return true;
}

bool btRigidBody::setPhysXVelocities(const btVector3& linear, const btVector3& angular, bool autowake)
{
	if (m_physXSimulationDisabled) return false;
	if (!m_physXRuntime.enabled() || !btConstraintVectorFinite(linear) || !btConstraintVectorFinite(angular)) return false;
	setLinearVelocity(linear);
	setAngularVelocity(angular);
	if (autowake || !linear.isZero() || !angular.isZero())
	{
		m_physXRuntime.wake(autowake);
		forceActivationState(DISABLE_DEACTIVATION);
	}
	return true;
}

bool btRigidBody::addPhysXForce(const btVector3& force, const btVector3& torque, bool autowake)
{
	if (m_physXSimulationDisabled) return false;
	if (!m_physXRuntime.enabled() || !btConstraintVectorFinite(force) || !btConstraintVectorFinite(torque)) return false;
	applyCentralForce(force);
	applyTorque(torque);
	if (autowake || !force.isZero() || !torque.isZero())
	{
		m_physXRuntime.wake(autowake);
		forceActivationState(DISABLE_DEACTIVATION);
	}
	return true;
}

bool btRigidBody::capturePhysXRuntime(btPhysXRigidRuntimeSnapshot& s) const
{
	if (!m_physXRuntime.enabled()) return false;
	s.m_runtime = m_physXRuntime;
	s.m_forces = m_physXForces;
	s.m_tgs = m_physXTgsSettings;
	s.m_linearFactor = getLinearFactor();
	s.m_angularFactor = getAngularFactor();
	s.m_pose = getCenterOfMassTransform();
	s.m_linearVelocity = m_linearVelocity;
	s.m_angularVelocity = m_angularVelocity;
	s.m_force = m_totalForce;
	s.m_torque = m_totalTorque;
	return true;
}

bool btRigidBody::restorePhysXRuntime(const btPhysXRigidRuntimeSnapshot& s)
{
	if (m_physXSimulationDisabled) return false;
	if (isStaticOrKinematicObject() || !s.m_forces.valid() || !s.m_runtime.valid(1) || !btConstraintVectorFinite(s.m_pose.getOrigin()) ||
		!btConstraintVectorFinite(s.m_linearVelocity) || !btConstraintVectorFinite(s.m_angularVelocity) ||
		!btConstraintVectorFinite(s.m_force) || !btConstraintVectorFinite(s.m_torque)) return false;
	if (s.m_runtime.m_sleeping && (s.m_forces.loaded() || !s.m_linearVelocity.isZero() || !s.m_angularVelocity.isZero() ||
		!s.m_force.isZero() || !s.m_torque.isZero())) return false;
	if (!validPose(s.m_pose) || !s.m_tgs.valid() || !btPhysXTgsIsAxisMask(s.m_linearFactor) ||
		!btPhysXTgsIsAxisMask(s.m_angularFactor)) return false;
	setLinearFactor(s.m_linearFactor);
	setAngularFactor(s.m_angularFactor);
	m_physXTgsSettings = s.m_tgs;
	const unsigned serial = m_physXRuntime.m_sleepTransitions + (m_physXRuntime.m_sleeping != s.m_runtime.m_sleeping);
	m_physXRuntime = s.m_runtime;
	m_physXRuntime.m_sleepTransitions = serial;
	m_physXForces = s.m_forces;
	setCenterOfMassTransform(s.m_pose);
	setInterpolationWorldTransform(s.m_pose);
	setLinearVelocity(s.m_linearVelocity);
	setAngularVelocity(s.m_angularVelocity);
	setInterpolationLinearVelocity(m_linearVelocity);
	setInterpolationAngularVelocity(m_angularVelocity);
	m_totalForce = s.m_force;
	m_totalTorque = s.m_torque;
	forceActivationState(m_physXRuntime.m_sleeping ? ISLAND_SLEEPING : DISABLE_DEACTIVATION);
	return true;
}

btConstraintStatus btPhysXArticulation::setRuntimeSettings(const btPhysXRuntimeSettings& settings, btScalar length)
{
	if (!m_runtime.configure(getLinkCount(),settings,true,length)) return invalid("invalid tree runtime parameters");
	++m_stateVersion;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulation::setLinkMotionSettings(int link, const btPhysXMotionSettings& settings)
{
	if (!m_runtime.enabled() || link < 0 || link >= getLinkCount() || !settings.valid())
		return invalid("invalid link runtime parameters");
	m_runtime.m_motion[link] = settings;
	++m_stateVersion;
	return btConstraintStatus();
}

void btPhysXArticulation::autoWake(bool reset, bool force)
{
	if (reset || force) m_runtime.wake(reset);
}

btConstraintStatus btPhysXArticulation::setWakeCounter(btScalar seconds)
{
	if (!m_runtime.setCounter(seconds)) return invalid("invalid or disabled tree wake counter");
	++m_stateVersion;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulation::wakeUp()
{
	if (!m_runtime.enabled()) return invalid("tree runtime disabled");
	m_runtime.wake();
	++m_stateVersion;
	return btConstraintStatus();
}

btConstraintStatus btPhysXArticulation::putToSleep()
{
	if (!m_runtime.enabled()) return invalid("tree runtime disabled");
	btPhysXArticulationState next = m_state;
	next.m_rootLinearVelocity.setZero();
	next.m_rootAngularVelocity.setZero();
	for (int i = 0; i < next.m_jointVelocity.size(); ++i) next.m_jointVelocity[i] = 0;
	const btConstraintStatus status = commitState(next);
	if (status.isOk())
	{
		m_cacheLinkForces.resize(0);
		for (int i=0; i<m_linkLoads.size(); ++i) m_linkLoads[i].consume(true);
		m_cacheJointForces.resize(0);
		m_runtime.sleep();
	}
	return status;
}

btConstraintStatus btPhysXArticulation::setFixedBase(bool fixed, bool autowake)
{
	if (!getLinkCount()) return invalid("empty articulation");
	if (fixed == m_fixedBase) return btConstraintStatus();
	btPhysXArticulationState next = m_state;
	if (fixed)
	{
		next.m_rootLinearVelocity.setZero();
		next.m_rootAngularVelocity.setZero();
	}
	m_fixedBase = fixed;
	const btConstraintStatus status = commitState(next);
	if (!status.isOk()) m_fixedBase = !fixed;
	else { ++m_cacheGeneration; autoWake(autowake,false); }
	return status;
}

btConstraintStatus btPhysXArticulation::setState(const btPhysXArticulationState& state, bool autowake)
{
	const btConstraintStatus status = commitState(state);
	if (status.isOk()) autoWake(autowake,moving(state));
	return status;
}

void btPhysXArticulation::updateRuntime(btScalar dt, const btAlignedObjectArray<int>* interactions)
{
	if (!m_runtime.enabled() || isSleeping()) return;
	for (int i = 0; i < getLinkCount(); ++i)
	{
		const btPhysXArticulationLinkState& s = m_linkStates[i];
		m_runtime.update(i,dt,s.m_linearVelocity,s.m_comWorld.getBasis().transpose()*s.m_angularVelocity,
			m_links[i].m_inertia,1/m_links[i].m_mass,interactions ? (*interactions)[i] : 0,false,false);
	}
	m_runtime.finishUpdate();
}

bool btRigidBody::setPhysXKinematicTarget(const btTransform& target)
{
	if (m_physXSimulationDisabled) return false;
	if (!isKinematicObject() || m_physXRuntimeManaged || !validPose(target)) return false;
	m_physXKinematicTarget.resize(1);
	m_physXKinematicTarget[0] = target;
	m_physXKinematicPhase = 3;
	forceActivationState(DISABLE_DEACTIVATION);
	return true;
}

bool btRigidBody::getPhysXKinematicTarget(btTransform& target) const
{
	if (!isKinematicObject() || m_physXKinematicPhase != 3) return false;
	target = m_physXKinematicTarget[0];
	return true;
}

void btRigidBody::preparePhysXKinematic(btScalar dt)
{
	if (m_physXKinematicPhase == 3)
	{
		const btTransform& target = m_physXKinematicTarget[0];
		setLinearVelocity((target.getOrigin()-getCenterOfMassPosition())/dt);
		btQuaternion q = (target.getRotation()*getOrientation().inverse()).normalized();
		if (q.w() < 0) q = -q;
		const btVector3 v(q.x(),q.y(),q.z());
		const btScalar length = v.length();
		setAngularVelocity(length > 0 ? v * (2*btAtan2(length,q.w())/(length*dt)) : btVector3(0,0,0));
	}
	else
	{
		setLinearVelocity(btVector3(0,0,0));
		setAngularVelocity(btVector3(0,0,0));
	}
}

void btRigidBody::finishPhysXKinematic()
{
	if (m_physXKinematicPhase == 3)
	{
		const btTransform& target = m_physXKinematicTarget[0];
		setCenterOfMassTransform(target);
		setInterpolationWorldTransform(target);
		if (getMotionState()) getMotionState()->setWorldTransform(target);
	}
	if (m_physXKinematicPhase > 0) --m_physXKinematicPhase;
	forceActivationState(m_physXKinematicPhase ? DISABLE_DEACTIVATION : ISLAND_SLEEPING);
}
