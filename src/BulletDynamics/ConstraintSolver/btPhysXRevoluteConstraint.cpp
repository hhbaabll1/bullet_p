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
// Revolute row geometry adapted from PhysX 5.6.1 ExtRevoluteJoint.cpp and
// ExtConstraintHelper.h. Bullet SI remains the default solver; an opt-in
// same-world TGS joint solver consumes the unconverted row semantics.
#include "btPhysXRevoluteConstraint.h"
#include "btPhysXJointGeometry.h"
#include "btPhysXTgsJointRows.h"
#include "btContactSolverInfo.h"
#include "BulletDynamics/Featherstone/btMultiBody.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btPhysXMultiBodyRevoluteConstraint.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Dynamics/btDiscreteDynamicsWorld.h"
#include "btConstraintSolver.h"
#include "LinearMath/btIDebugDraw.h"
#include <cstring>
#include <limits>

namespace
{
btConstraintStatus invalid(const char* s) { return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,s); }
bool finiteVector(const btVector3& v) { return btConstraintScalarFinite(v.x())&&btConstraintScalarFinite(v.y())&&btConstraintScalarFinite(v.z()); }
bool validTransform(const btTransform& t)
{
	if(!finiteVector(t.getOrigin()))return false;
	const btMatrix3x3& b=t.getBasis();
	for(int i=0;i<3;++i)
	{
		if(!finiteVector(b[i])||btFabs(b[i].length2()-1)>btScalar(1e-4))return false;
		for(int j=0;j<i;++j)if(btFabs(b[i].dot(b[j]))>btScalar(1e-4))return false;
	}
	return btFabs(b.determinant()-1)<btScalar(1e-4);
}
bool validFrame(const btConstraintLocalFrame& f)
{ return f.m_space>=BT_CONSTRAINT_COM_FRAME&&f.m_space<=BT_CONSTRAINT_WORLD_FRAME&&validTransform(f.m_transform); }
btConstraintStatus validateCommon(const btConstraintCommonParameters& c)
{
	if(!btConstraintScalarFinite(c.m_breakForce)||!btConstraintScalarFinite(c.m_breakTorque)||c.m_breakForce<0||c.m_breakTorque<0)return invalid("invalid Revolute break thresholds");
	for(int i=0;i<2;++i)if(!btConstraintScalarFinite(c.m_inverseMassScale[i])||!btConstraintScalarFinite(c.m_inverseInertiaScale[i])||c.m_inverseMassScale[i]<0||c.m_inverseInertiaScale[i]<0)return invalid("invalid Revolute mass scale");
	return btConstraintStatus();
}
bool endpointDynamic(const btPhysXRevoluteEndpoint& e)
{ return e.m_multiBody||(e.m_rigidBody&&(!e.m_rigidBody->isStaticObject()||e.m_rigidBody->isKinematicObject())); }
void zeroFeedback(btJointFeedback& f)
{f.m_appliedForceBodyA.setZero();f.m_appliedForceBodyB.setZero();f.m_appliedTorqueBodyA.setZero();f.m_appliedTorqueBodyB.setZero();}
void scalarBytes(btAlignedObjectArray<unsigned char>& out, btScalar value)
{
	double stored=static_cast<double>(value);uint64_t bits=0;std::memcpy(&bits,&stored,8);
	for(int i=0;i<8;++i)out.push_back(static_cast<unsigned char>(bits>>(8*i)));
}
btScalar readScalar(const btAlignedObjectArray<unsigned char>& in,int offset)
{
	uint64_t bits=0;for(int i=0;i<8;++i)bits|=uint64_t(in[offset+i])<<(8*i);
	double stored;std::memcpy(&stored,&bits,8);return static_cast<btScalar>(stored);
}
btConstraintStatus decode(const btConstraintDescription& d,bool& broken,btPhysXRevoluteParameters& p)
{
	if(d.m_category!=BT_CONSTRAINT_CATEGORY_REVOLUTE||((d.m_payloadVersion!=1||d.m_payload.size()!=75||d.m_payload[0]!=1)&&(d.m_payloadVersion!=2||d.m_payload.size()!=92||d.m_payload[0]!=2))||d.m_payload[1]>1||(d.m_payload[2]&~31))
		return btConstraintStatus(BT_CONSTRAINT_INVALID_FORMAT,"invalid Revolute payload");
	if(!d.m_id||d.m_objects.size()!=2||d.m_constraintReferences.size()!=0||d.m_objects[0]==d.m_objects[1]||!validFrame(d.m_frameA)||!validFrame(d.m_frameB))return invalid("invalid Revolute description");
	for(int i=0;i<2;++i)
	{
		const btConstraintObjectRef& r=d.m_objects[i];
		if(r.m_domain!=BT_CONSTRAINT_WORLD&&r.m_domain!=BT_CONSTRAINT_RIGID_BODY&&r.m_domain!=BT_CONSTRAINT_MULTIBODY_LINK)return invalid("invalid Revolute endpoint domain");
		if((r.m_domain==BT_CONSTRAINT_WORLD)!=(r.m_id==0)||(r.m_domain!=BT_CONSTRAINT_MULTIBODY_LINK&&r.m_link!=-1)||r.m_link< -1)return invalid("invalid Revolute endpoint identity");
	}
	broken=d.m_payload[1]!=0;
	const unsigned char flags=d.m_payload[2];p.m_limitEnabled=flags&1;p.m_driveEnabled=flags&2;p.m_freeSpin=flags&4;
	p.m_driveLimitsAreForces=flags&8;p.m_extendedLimits=flags&16;
	btScalar* values[]={&p.m_lower,&p.m_upper,&p.m_restitution,&p.m_bounceThreshold,&p.m_stiffness,&p.m_damping,
		&p.m_driveVelocity,&p.m_driveForceLimit,&p.m_driveGearRatio};
	for(int i=0;i<9;++i)*values[i]=readScalar(d.m_payload,3+8*i);
	if(d.m_payloadVersion==2&&(!btConstraintScalarFinite(readScalar(d.m_payload,75))||!btConstraintScalarFinite(readScalar(d.m_payload,83))||d.m_payload[91]>1))return invalid("invalid Revolute angle state");
    btConstraintStatus s=p.validate();return s.isOk()?validateCommon(d.m_common):s;
}
}

btPhysXRevoluteParameters::btPhysXRevoluteParameters()
	:m_lower(-SIMD_HALF_PI),m_upper(SIMD_HALF_PI),m_restitution(0),m_bounceThreshold(btScalar(.5)),
	 m_stiffness(0),m_damping(0),m_driveVelocity(0),m_driveForceLimit(SIMD_INFINITY),m_driveGearRatio(1),
	 m_limitEnabled(false),m_driveEnabled(false),m_freeSpin(false),m_driveLimitsAreForces(true),m_extendedLimits(false){}
btConstraintStatus btPhysXRevoluteParameters::validate() const
{
	if(!btConstraintScalarFinite(m_lower)||!btConstraintScalarFinite(m_upper)||m_lower<=-SIMD_2_PI||m_upper>=SIMD_2_PI||m_lower>m_upper)
		return invalid("invalid Revolute angle limits");
	if(!btConstraintScalarFinite(m_restitution)||m_restitution<0||m_restitution>1||
		!btConstraintScalarFinite(m_bounceThreshold)||m_bounceThreshold<0||
		!btConstraintScalarFinite(m_stiffness)||m_stiffness<0||!btConstraintScalarFinite(m_damping)||m_damping<0)
		return invalid("invalid Revolute limit response");
	if(!btConstraintScalarFinite(m_driveVelocity)||!btConstraintScalarFinite(m_driveForceLimit)||m_driveForceLimit<0||
		!btConstraintScalarFinite(m_driveGearRatio)||m_driveGearRatio<=0)
		return invalid("invalid Revolute drive");
	return btConstraintStatus();
}

btTransform btPhysXRevoluteEndpoint::comWorld() const
{
	if(m_rigidBody)return m_rigidBody->getCenterOfMassTransform();
	if(m_multiBody)return m_link<0?m_multiBody->getBaseWorldTransform():m_multiBody->getLink(m_link).m_cachedWorldTransform;
	return btTransform::getIdentity();
}
btTransform btPhysXRevoluteEndpoint::frameWorld(const btConstraintLocalFrame& f) const
{return f.m_space==BT_CONSTRAINT_WORLD_FRAME?f.m_transform:comWorld()*(f.m_space==BT_CONSTRAINT_ACTOR_FRAME?m_actorToCom*f.m_transform:f.m_transform);}
btVector3 btPhysXRevoluteEndpoint::angularVelocityWorld() const
{
	if(m_rigidBody)return m_rigidBody->getAngularVelocity();
	if(!m_multiBody)return btVector3(0,0,0);
	if(m_link<0)return m_multiBody->getBaseOmega();
	btAlignedObjectArray<btVector3> omega,velocity;
	const int count=m_multiBody->getNumLinks()+1;omega.resize(count);velocity.resize(count);
	m_multiBody->compTreeLinkVelocities(&omega[0],&velocity[0]);
	return m_multiBody->getLink(m_link).m_cachedWorldTransform.getBasis()*omega[m_link+1];
}
btCollisionObject* btPhysXRevoluteEndpoint::collider() const
{return m_rigidBody?static_cast<btCollisionObject*>(m_rigidBody):m_multiBody?(m_link<0?m_multiBody->getBaseCollider():m_multiBody->getLink(m_link).m_collider):0;}
void btPhysXRevoluteEndpoint::wake() const
{if(m_rigidBody)m_rigidBody->activate(true);if(m_multiBody)m_multiBody->wakeUp();if(collider())collider()->activate(true);}
bool btPhysXRevoluteEndpoint::valid() const
{return !(m_rigidBody&&m_multiBody)&&(!m_multiBody?m_link==-1:(m_link>=-1&&m_link<m_multiBody->getNumLinks()))&&validTransform(m_actorToCom);}
bool btPhysXRevoluteEndpoint::sameObject(const btPhysXRevoluteEndpoint& o) const
{return m_rigidBody==o.m_rigidBody&&m_multiBody==o.m_multiBody&&m_link==o.m_link;}

int btBuildPhysXRevoluteRows(const btTransform& a,const btTransform& b,const btVector3& comA,const btVector3& comB,
	const btPhysXRevoluteParameters& p,btScalar angle,btPhysXRevoluteRow rows[8])
{
	if(!p.validate().isOk()||!btConstraintScalarFinite(angle))return 0;
	// The same storage is reused every simulation step. A row can change from
	// drive to limit (or soft to hard) after a parameter update.
	for(int i=0;i<8;++i)rows[i]=btPhysXRevoluteRow();
	btQuaternion qa=a.getRotation(),qb=b.getRotation();
	if(!p.m_extendedLimits&&qa.dot(qb)<0)qb=-qb;
	const btQuaternion rel=qa.inverse()*qb;
	const btVector3 va(qa.x(),qa.y(),qa.z()),vb(qb.x(),qb.y(),qb.z());
	const btScalar d=qa.w()*qb.w()-va.dot(vb);
	const btVector3 c=vb*qa.w()+va*qb.w();
	btVector3 axes[3];
	axes[0]=(va*vb.x()+vb*va.x()+btVector3(d,c.z(),-c.y()))*btScalar(.5);
	axes[1]=(va*vb.y()+vb*va.y()+btVector3(-c.z(),d,c.x()))*btScalar(.5);
	axes[2]=(va*vb.z()+vb*va.z()+btVector3(c.y(),-c.x(),d))*btScalar(.5);
	if(qa.w()*qb.w()+va.dot(vb)==0)for(int i=0;i<3;++i)axes[i][i]+=SIMD_EPSILON;
	const btVector3 ra=a.getOrigin()-comA,rb=b.getOrigin()-comB;
	int n=0;
	for(int i=0;i<3;++i)
	{
		btPhysXRevoluteRow& r=rows[n++];const btVector3 axis=a.getBasis().getColumn(i);
		r.m_linearA=axis;r.m_linearB=-axis;r.m_angularA=ra.cross(axis);r.m_angularB=-rb.cross(axis);
		r.m_error=(a.getOrigin()-b.getOrigin()).dot(axis);r.m_angular=false;
	}
	const bool locked=p.m_limitEnabled&&p.m_lower>=p.m_upper;
	for(int i=1;i<=2;++i)
	{
		btPhysXRevoluteRow& r=rows[n++];r.m_linearA.setZero();r.m_linearB.setZero();
		r.m_angularA=axes[i];r.m_angularB=-axes[i];r.m_error=-rel[i];r.m_angular=true;
	}
	if(locked)
	{
		btPhysXRevoluteRow& r=rows[n++];r.m_linearA.setZero();r.m_linearB.setZero();
		r.m_angularA=axes[0];r.m_angularB=-axes[0];r.m_error=-rel.x();r.m_angular=true;
		return n;
	}
	const btVector3 axis=a.getBasis().getColumn(0);
	if(p.m_driveEnabled)
	{
		btPhysXRevoluteRow& r=rows[n++];r.m_linearA.setZero();r.m_linearB.setZero();
		r.m_angularA=-axis;r.m_angularB=axis*p.m_driveGearRatio;r.m_angular=true;r.m_drive=true;
		r.m_targetVelocity=p.m_driveVelocity;r.m_lower=-p.m_driveForceLimit;r.m_upper=p.m_driveForceLimit;
		if(p.m_freeSpin&&p.m_driveVelocity>0)r.m_lower=0;
		if(p.m_freeSpin&&p.m_driveVelocity<0)r.m_upper=0;
	}
	if(p.m_limitEnabled)
	{
		const bool soft=p.m_stiffness>0||p.m_damping>0;
		for(int side=0;side<2;++side)
		{
			if(soft&&(side==0?angle>=p.m_lower:angle<=p.m_upper))continue;
			btPhysXRevoluteRow& r=rows[n++];r.m_linearA.setZero();r.m_linearB.setZero();
			r.m_angularA=side==0?-axis:axis;r.m_angularB=-r.m_angularA;
			r.m_error=side==0?angle-p.m_lower:p.m_upper-angle;
			r.m_angular=true;r.m_limit=true;r.m_soft=soft;r.m_lower=0;r.m_upper=SIMD_INFINITY;
			r.m_stiffness=p.m_stiffness;r.m_damping=p.m_damping;
			r.m_restitution=p.m_restitution;r.m_bounceThreshold=p.m_bounceThreshold;
		}
	}
	return n;
}

btConstraintStatus btCompletePhysXRevoluteRow(const btPhysXRevoluteRow& r,btScalar w,btScalar v,
	btScalar dt,btScalar erp,btScalar solverDamping,btScalar& diagonal,btScalar& rhs,btScalar& cfm)
{
	diagonal=rhs=cfm=0;
	if(!btConstraintScalarFinite(w)||!btConstraintScalarFinite(v)||!btConstraintScalarFinite(dt)||dt<=0||
		!btConstraintScalarFinite(erp)||!btConstraintScalarFinite(solverDamping)||!btConstraintScalarFinite(r.m_error))
		return invalid("invalid Revolute row coefficients");
	if(w<=SIMD_EPSILON)return btConstraintStatus();
	if(r.m_soft)
	{
		const btScalar a=dt*(dt*r.m_stiffness+r.m_damping),denominator=1+a*w;
		if(!btConstraintScalarFinite(denominator)||denominator<=SIMD_EPSILON)return invalid("singular Revolute spring");
		diagonal=a/denominator;rhs=(-dt*r.m_stiffness*r.m_error-a*v)/denominator;cfm=1/denominator;
	}
	else
	{
		btScalar target=r.m_targetVelocity-erp*r.m_error/dt;
		if(r.m_limit&&r.m_error<0&&r.m_restitution>0&&v< -r.m_bounceThreshold)
			target=btMax(target,-r.m_restitution*v);
		diagonal=1/w;rhs=(target-solverDamping*v)/w;
	}
	if(!btConstraintScalarFinite(diagonal)||!btConstraintScalarFinite(rhs)||!btConstraintScalarFinite(cfm))
		return invalid("Revolute row coefficient overflow");
	return btConstraintStatus();
}

btPhysXRevoluteState::btPhysXRevoluteState(const btPhysXRevoluteEndpoint& a,const btPhysXRevoluteEndpoint& b,const btTransform& fa,const btTransform& fb)
	: m_linearImpulse(0,0,0),m_angularImpulse(0,0,0),m_jointOffset(0,0,0),m_angle(0),m_lastWrappedAngle(0),
	  m_rowCount(0),m_broken(false),m_angleInitialized(false)
{
	m_endpoints[0]=a;m_endpoints[1]=b;m_frames[0].m_transform=fa;m_frames[1].m_transform=fb;
	m_common.m_outputForce=true;zeroFeedback(m_feedback);
}
btConstraintStatus btPhysXRevoluteState::setFrames(const btConstraintLocalFrame& a,const btConstraintLocalFrame& b)
{
	if(!validFrame(a)||!validFrame(b))return invalid("invalid Revolute frames");
	m_frames[0]=a;m_frames[1]=b;m_angleInitialized=false;if(m_common.m_autoWake)for(int i=0;i<2;++i)m_endpoints[i].wake();return m_status=btConstraintStatus();
}
btConstraintStatus btPhysXRevoluteState::setParameters(const btPhysXRevoluteParameters& p)
{
	btConstraintStatus s=p.validate();if(!s.isOk())return s;
	if(p.m_extendedLimits!=m_parameters.m_extendedLimits)m_angleInitialized=false;
	m_parameters=p;if(m_common.m_autoWake)for(int i=0;i<2;++i)m_endpoints[i].wake();return m_status=btConstraintStatus();
}
btConstraintStatus btPhysXRevoluteState::setCommonParameters(const btConstraintCommonParameters& c)
{
	btConstraintStatus s=validateCommon(c);if(!s.isOk())return s;
	m_common=c;if(c.m_autoWake)for(int i=0;i<2;++i)m_endpoints[i].wake();return m_status=btConstraintStatus();
}
void btPhysXRevoluteState::repair()
{m_broken=false;if(m_common.m_autoWake)for(int i=0;i<2;++i)m_endpoints[i].wake();}
btScalar btPhysXRevoluteState::getVelocity() const
{return (m_endpoints[1].angularVelocityWorld()-m_endpoints[0].angularVelocityWorld()).length();}
int btPhysXRevoluteState::prepareRevolute()
{
	m_rowCount=0;m_linearImpulse.setZero();m_angularImpulse.setZero();zeroFeedback(m_feedback);
	if(!m_endpoints[0].valid()||!m_endpoints[1].valid()||m_endpoints[0].sameObject(m_endpoints[1])||(!endpointDynamic(m_endpoints[0])&&!endpointDynamic(m_endpoints[1])))
	{m_status=invalid("invalid Revolute endpoint pair");return 0;}
	m_status=m_parameters.validate();if(!m_status.isOk()||!m_common.m_enabled||m_broken)return 0;
	const btTransform a=m_endpoints[0].frameWorld(m_frames[0]),b=m_endpoints[1].frameWorld(m_frames[1]);
	if(!validTransform(a)||!validTransform(b)){m_status=invalid("invalid Revolute geometry");return 0;}
	refreshAngle();if(!m_status.isOk())return 0;
	m_jointOffset=b.getOrigin()-m_endpoints[0].comWorld().getOrigin();
	m_rowCount=btBuildPhysXRevoluteRows(a,b,m_endpoints[0].comWorld().getOrigin(),m_endpoints[1].comWorld().getOrigin(),m_parameters,m_angle,m_rows);
	for(int i=0;i<m_rowCount;++i)if(!finiteVector(m_rows[i].m_linearA)||!finiteVector(m_rows[i].m_angularA)||!btConstraintScalarFinite(m_rows[i].m_error))
	{m_status=invalid("invalid Revolute row");return 0;}
	m_status=btConstraintStatus();return m_rowCount;
}
btScalar btPhysXRevoluteState::getCurrentWrappedAngle() const
{
    const btQuaternion a = m_endpoints[0].frameWorld(m_frames[0]).getRotation();
    const btQuaternion b = m_endpoints[1].frameWorld(m_frames[1]).getRotation();
    const btQuaternion relative = a.inverse() * (a.dot(b) < 0 ? -b : b);
    return btPhysXJointGeometry::nativeTwistAngle(relative);
}

btScalar btPhysXRevoluteState::getCouplingAngle() const
{
    btQuaternion rotation[2];
    for (int i = 0; i < 2; ++i)
    {
        const btPhysXRevoluteEndpoint& endpoint = m_endpoints[i];
        const btQuaternion com = endpoint.m_rigidBody ? endpoint.m_rigidBody->getCenterOfMassRotation() :
            endpoint.comWorld().getRotation();
        rotation[i] = btPhysXJointGeometry::nativeFrameRotation(com, endpoint.m_actorToCom, m_frames[i]);
    }
    return btPhysXJointGeometry::nativeRelativeTwist(rotation[0], rotation[1]);
}

void btPhysXRevoluteState::refreshAngle()
{
	const btTransform a=m_endpoints[0].frameWorld(m_frames[0]),b=m_endpoints[1].frameWorld(m_frames[1]);
	btQuaternion qa=a.getRotation(),qb=b.getRotation();
	if(!m_parameters.m_extendedLimits&&qa.dot(qb)<0)qb=-qb;
	const btQuaternion relative=qa.inverse()*qb;
	const btScalar norm=btSqrt(relative.x()*relative.x()+relative.w()*relative.w());
	if(norm<=SIMD_EPSILON){m_status=invalid("undefined Revolute twist at 180-degree swing");return;}
	btScalar wrapped=btScalar(2)*btAtan2(relative.x(),relative.w());
	if(wrapped>SIMD_PI)wrapped-=SIMD_2_PI;if(wrapped<=-SIMD_PI)wrapped+=SIMD_2_PI;
	if(!m_angleInitialized){m_angle=wrapped;m_angleInitialized=true;}
	else if(m_parameters.m_extendedLimits)
	{
		btScalar delta=wrapped-m_lastWrappedAngle;
		if(delta>SIMD_PI)delta-=SIMD_2_PI;if(delta< -SIMD_PI)delta+=SIMD_2_PI;
		m_angle+=delta;
	}
	else m_angle=wrapped;
	m_lastWrappedAngle=wrapped;
	m_status=btConstraintStatus();
}
void btPhysXRevoluteState::finishRevoluteRow(int i,btScalar impulse,btScalar dt)
{
	const btPhysXRevoluteRow& r=m_rows[i];if(!r.m_drive){m_linearImpulse+=r.m_linearA*impulse;m_angularImpulse+=r.m_angularA*impulse;}
	if(m_common.m_outputForce&&!r.m_drive)
	{
		m_feedback.m_appliedForceBodyA+=r.m_linearA*(impulse/dt);m_feedback.m_appliedForceBodyB+=r.m_linearB*(impulse/dt);
		m_feedback.m_appliedTorqueBodyA+=r.m_angularA*(impulse/dt);m_feedback.m_appliedTorqueBodyB+=r.m_angularB*(impulse/dt);
	}
	if(i==m_rowCount-1)
	{
		const btVector3 torqueAtJoint=m_angularImpulse-m_jointOffset.cross(m_linearImpulse);
		if(m_linearImpulse.length()/dt>m_common.m_breakForce||torqueAtJoint.length()/dt>m_common.m_breakTorque)m_broken=true;
	}
}
void btPhysXRevoluteState::debugDrawRevolute(btIDebugDraw* drawer) const
{if(drawer){drawer->drawTransform(m_endpoints[0].frameWorld(m_frames[0]),btScalar(.1));drawer->drawTransform(m_endpoints[1].frameWorld(m_frames[1]),btScalar(.1));}}
btConstraintStatus btPhysXRevoluteState::validateDescription(const btConstraintDescription& d)
{bool broken;btPhysXRevoluteParameters p;return decode(d,broken,p);}
btConstraintStatus btPhysXRevoluteState::writeDescription(uint64_t id,const btConstraintObjectRef& a,const btConstraintObjectRef& b,btConstraintDescription& d) const
{
	btConstraintDescription n;n.m_id=id;n.m_category=BT_CONSTRAINT_CATEGORY_REVOLUTE;n.m_objects.push_back(a);n.m_objects.push_back(b);
	n.m_frameA=m_frames[0];n.m_frameB=m_frames[1];n.m_common=m_common;n.m_payloadVersion=1;
	n.m_payload.push_back(1);n.m_payload.push_back(m_broken?1:0);
	n.m_payload.push_back((m_parameters.m_limitEnabled?1:0)|(m_parameters.m_driveEnabled?2:0)|
		(m_parameters.m_freeSpin?4:0)|(m_parameters.m_driveLimitsAreForces?8:0)|(m_parameters.m_extendedLimits?16:0));
	const btScalar values[]={m_parameters.m_lower,m_parameters.m_upper,m_parameters.m_restitution,m_parameters.m_bounceThreshold,
		m_parameters.m_stiffness,m_parameters.m_damping,m_parameters.m_driveVelocity,m_parameters.m_driveForceLimit,m_parameters.m_driveGearRatio};
	for(int i=0;i<9;++i)scalarBytes(n.m_payload,values[i]);
    if(m_angleInitialized){n.m_payloadVersion=2;n.m_payload[0]=2;scalarBytes(n.m_payload,m_angle);scalarBytes(n.m_payload,m_lastWrappedAngle);n.m_payload.push_back(1);}
	btConstraintStatus s=validateDescription(n);if(!s.isOk())return s;
	d.m_objects.clear();d.m_constraintReferences.clear();d.m_payload.clear();d=n;return s;
}
btConstraintStatus btPhysXRevoluteState::readDescription(const btConstraintDescription& d)
{
	bool broken;btPhysXRevoluteParameters p;btConstraintStatus s=decode(d,broken,p);if(!s.isOk())return s;
	m_frames[0]=d.m_frameA;m_frames[1]=d.m_frameB;m_common=d.m_common;m_parameters=p;m_broken=broken;m_angleInitialized=false;
    if(d.m_payloadVersion==2){m_angle=readScalar(d.m_payload,75);m_lastWrappedAngle=readScalar(d.m_payload,83);m_angleInitialized=d.m_payload[91]!=0;}
	if(m_common.m_autoWake)for(int i=0;i<2;++i)m_endpoints[i].wake();return m_status=btConstraintStatus();
}

btPhysXRevoluteConstraint::btPhysXRevoluteConstraint(btRigidBody& a,btRigidBody& b,const btTransform& fa,const btTransform& fb)
	:btTypedConstraint(PHYSX_REVOLUTE_CONSTRAINT_TYPE,a,b),btPhysXRevoluteState(btPhysXRevoluteEndpoint(&a),btPhysXRevoluteEndpoint(&b),fa,fb){}
btPhysXRevoluteConstraint::btPhysXRevoluteConstraint(btRigidBody& a,const btTransform& fa,const btTransform& fw)
	:btTypedConstraint(PHYSX_REVOLUTE_CONSTRAINT_TYPE,a),btPhysXRevoluteState(btPhysXRevoluteEndpoint(&a),btPhysXRevoluteEndpoint(),fa,fw){}
btPhysXRevoluteConstraint::btPhysXRevoluteConstraint(const btTransform& fw,btRigidBody& b,const btTransform& fb)
	:btTypedConstraint(PHYSX_REVOLUTE_CONSTRAINT_TYPE,getFixedBody(),b),
	 btPhysXRevoluteState(btPhysXRevoluteEndpoint(),btPhysXRevoluteEndpoint(&b),fw,fb){}
void btPhysXRevoluteConstraint::getInfo1(btConstraintInfo1* info)
{info->m_numConstraintRows=prepareRevolute();info->nub=0;}
bool btPhysXRevoluteConstraint::getPhysXTgsJointRows(btPhysXTgsJointRows& out)
{
	out.m_owner=this;out.m_rows.clear();
	const int count=prepareRevolute();
	if(!m_status.isOk())return false;
	out.m_anchorA=m_endpoints[0].frameWorld(m_frames[0]).getOrigin();
	out.m_anchorB=m_endpoints[1].frameWorld(m_frames[1]).getOrigin();
	out.m_breakForce=m_common.m_breakForce;out.m_breakTorque=m_common.m_breakTorque;
    out.m_body0WorldOffset=out.m_anchorB-getRigidBodyA().getCenterOfMassPosition();
    out.m_linearMassScaleA=m_common.m_inverseMassScale[0];
	out.m_linearMassScaleB=m_common.m_inverseMassScale[1];
	out.m_angularMassScaleA=m_common.m_inverseInertiaScale[0];
	out.m_angularMassScaleB=m_common.m_inverseInertiaScale[1];
	for(int i=0;i<count;++i)
	{
		const btPhysXRevoluteRow& source=m_rows[i];
		btPhysXTgs1DRow r;
		r.m_linearA=source.m_linearA;r.m_linearB=source.m_linearB;
		r.m_angularA=source.m_angularA;r.m_angularB=source.m_angularB;
		r.m_geometricError=source.m_error;r.m_velocityTarget=source.m_targetVelocity;
		r.m_minImpulse=source.m_lower;r.m_maxImpulse=source.m_upper;
		r.m_stiffness=source.m_stiffness;r.m_damping=source.m_damping;
		r.m_restitution=source.m_restitution;r.m_bounceThreshold=source.m_bounceThreshold;
		r.m_angular=source.m_angular;r.m_spring=source.m_soft;
		r.m_drive=source.m_drive;
		r.m_restitutionEnabled=source.m_limit&&!source.m_soft&&source.m_restitution>0;
		r.m_driveLimitIsForce=source.m_drive&&m_parameters.m_driveLimitsAreForces;
		r.m_keepBias=source.m_limit&&!source.m_soft&&source.m_error>0;
		r.m_equality=!source.m_drive&&!source.m_limit;
        r.m_outputForce=!source.m_drive;
        r.m_solveHint=r.m_equality?BT_TGS_HINT_EQUALITY:(source.m_limit&&!source.m_soft?BT_TGS_HINT_INEQUALITY:BT_TGS_HINT_NONE);
		out.m_rows.push_back(r);
	}
	return true;
}
void btPhysXRevoluteConstraint::onPhysXTgsStepComplete()
{refreshAngle();}
void btPhysXRevoluteConstraint::getInfo2(btConstraintInfo2* info)
{
	for(int i=0;i<m_rowCount;++i)
	{
		const int o=i*info->rowskip;const btPhysXRevoluteRow& r=m_rows[i];
		for(int j=0;j<3;++j)
		{info->m_J1linearAxis[o+j]=r.m_linearA[j];info->m_J1angularAxis[o+j]=r.m_angularA[j];info->m_J2linearAxis[o+j]=r.m_linearB[j];info->m_J2angularAxis[o+j]=r.m_angularB[j];}
		info->m_constraintError[o]=r.m_targetVelocity-info->erp*r.m_error*info->fps;
		const btScalar driveScale=r.m_drive&&m_parameters.m_driveLimitsAreForces?btScalar(1)/info->fps:btScalar(1);
		info->m_lowerLimit[o]=r.m_lower*driveScale;info->m_upperLimit[o]=r.m_upper*driveScale;
	}
}
bool btPhysXRevoluteConstraint::finalizeExtensionRow(btSolverConstraint& r,int index,const btContactSolverInfo& info,const btSolverBody& a,const btSolverBody& b)
{
	r.m_linearResponseOffsetA=m_common.m_inverseMassScale[0]-1;r.m_linearResponseOffsetB=m_common.m_inverseMassScale[1]-1;
	r.m_angularComponentA=getRigidBodyA().getInvInertiaTensorWorld()*r.m_relpos1CrossNormal*getRigidBodyA().getAngularFactor()*m_common.m_inverseInertiaScale[0];
	r.m_angularComponentB=getRigidBodyB().getInvInertiaTensorWorld()*r.m_relpos2CrossNormal*getRigidBodyB().getAngularFactor()*m_common.m_inverseInertiaScale[1];
	const btScalar w=r.m_contactNormal1.dot(r.m_contactNormal1*a.internalGetInvMass()*m_common.m_inverseMassScale[0]*getRigidBodyA().getLinearFactor())+
		r.m_contactNormal2.dot(r.m_contactNormal2*b.internalGetInvMass()*m_common.m_inverseMassScale[1]*getRigidBodyB().getLinearFactor())+
		r.m_relpos1CrossNormal.dot(r.m_angularComponentA*getRigidBodyA().getAngularFactor())+r.m_relpos2CrossNormal.dot(r.m_angularComponentB*getRigidBodyB().getAngularFactor());
	const btScalar v=r.m_contactNormal1.dot(getRigidBodyA().getLinearVelocity()+a.m_externalForceImpulse)+r.m_contactNormal2.dot(getRigidBodyB().getLinearVelocity()+b.m_externalForceImpulse)+
		r.m_relpos1CrossNormal.dot(getRigidBodyA().getAngularVelocity()+a.m_externalTorqueImpulse)+r.m_relpos2CrossNormal.dot(getRigidBodyB().getAngularVelocity()+b.m_externalTorqueImpulse);
	r.m_frictionIndex=index;r.m_cfm=0;
	if(!btConstraintScalarFinite(w)||!btConstraintScalarFinite(v)||w<=SIMD_EPSILON)
	{r.m_lowerLimit=r.m_upperLimit=r.m_rhs=r.m_jacDiagABInv=0;return true;}
	btConstraintStatus s=btCompletePhysXRevoluteRow(m_rows[index],w,v,info.m_timeStep,info.m_erp,info.m_damping,
		r.m_jacDiagABInv,r.m_rhs,r.m_cfm);
	if(!s.isOk()){m_status=s;r.m_lowerLimit=r.m_upperLimit=r.m_rhs=r.m_jacDiagABInv=0;}
	return true;
}
void btPhysXRevoluteConstraint::onExtensionRowSolved(int index,btScalar impulse,btScalar dt)
{finishRevoluteRow(index,impulse,dt);}
void btPhysXRevoluteConstraint::setParam(int,btScalar,int)
{m_status=btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"use Revolute frames and common parameters");}
btScalar btPhysXRevoluteConstraint::getParam(int,int) const
{return std::numeric_limits<btScalar>::quiet_NaN();}

btPhysXRevoluteFactory::btPhysXRevoluteFactory(btDiscreteDynamicsWorld& w,const btPhysXRevoluteResolver& r)
	:m_world(w),m_multiWorld(0),m_resolver(r){}
btPhysXRevoluteFactory::btPhysXRevoluteFactory(btMultiBodyDynamicsWorld& w,const btPhysXRevoluteResolver& r)
	:m_world(w),m_multiWorld(&w),m_resolver(r){}
btPhysXRevoluteFactory::~btPhysXRevoluteFactory()
{while(m_entries.size())remove(m_entries[m_entries.size()-1].m_id);}
btConstraintStatus btPhysXRevoluteFactory::resolveDescription(const btConstraintDescription& d,btPhysXRevoluteEndpoint (&e)[2]) const
{
	btConstraintStatus s=btPhysXRevoluteState::validateDescription(d);if(!s.isOk())return s;
	for(int i=0;i<2;++i)
	{
		if(d.m_objects[i].m_domain==BT_CONSTRAINT_WORLD)e[i]=btPhysXRevoluteEndpoint();
		else {s=m_resolver.resolve(d.m_objects[i],e[i]);if(!s.isOk())return s;}
		if(!e[i].valid())return invalid("resolver returned invalid Revolute endpoint");
		if((d.m_objects[i].m_domain==BT_CONSTRAINT_WORLD&&(e[i].m_rigidBody||e[i].m_multiBody))||
			(d.m_objects[i].m_domain==BT_CONSTRAINT_RIGID_BODY&&(!e[i].m_rigidBody||e[i].m_multiBody))||
			(d.m_objects[i].m_domain==BT_CONSTRAINT_MULTIBODY_LINK&&(!e[i].m_multiBody||e[i].m_rigidBody||e[i].m_link!=d.m_objects[i].m_link)))return invalid("Revolute endpoint type mismatch");
		if(e[i].m_multiBody)
		{
			if(!m_multiWorld)return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"MultiBody world required");
			bool found=false;for(int j=0;j<m_multiWorld->getNumMultibodies();++j)if(m_multiWorld->getMultiBody(j)==e[i].m_multiBody){found=true;break;}
			if(!found)return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE,"endpoint MultiBody is not in world");
			// Bullet's island dispatcher identifies a MultiBody constraint through
			// its link collider. Without one, the world silently skips the rows.
			if(!e[i].collider())return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"MultiBody Revolute endpoint needs a registered collider");
		}
		if(e[i].collider())
		{
			bool found=false;const btCollisionObjectArray& objects=m_world.getCollisionObjectArray();
			for(int j=0;j<objects.size();++j)if(objects[j]==e[i].collider()){found=true;break;}
			if(!found)return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE,"endpoint collider is not in world");
		}
	}
	if(e[0].sameObject(e[1])||(!endpointDynamic(e[0])&&!endpointDynamic(e[1])))return invalid("invalid Revolute endpoint pair");
	return btConstraintStatus();
}
btConstraintStatus btPhysXRevoluteFactory::canCreate(const btConstraintDescription& d) const
{
	if(find(d.m_id))return btConstraintStatus(BT_CONSTRAINT_DUPLICATE_ID,"Revolute id exists");
	btPhysXRevoluteEndpoint e[2];btConstraintStatus s=resolveDescription(d,e);if(!s.isOk())return s;
	const btConstraintSolverType type=m_world.getConstraintSolver()->getSolverType();
	if(type!=BT_SEQUENTIAL_IMPULSE_SOLVER&&type!=BT_MULTIBODY_SOLVER)return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"Revolute solver backend has no local-response hook");
	return btConstraintStatus();
}
void btPhysXRevoluteFactory::updateCollision(Entry& e,bool enabled)
{
	if(!e.m_colliders[0]||!e.m_colliders[1]||e.m_ignored==!enabled)return;
	if(!enabled)
	{
		bool already=false;for(int i=0;i<m_entries.size();++i)if(m_entries[i].m_ignored&&
			((m_entries[i].m_colliders[0]==e.m_colliders[0]&&m_entries[i].m_colliders[1]==e.m_colliders[1])||
			 (m_entries[i].m_colliders[1]==e.m_colliders[0]&&m_entries[i].m_colliders[0]==e.m_colliders[1])))already=true;
		if(!already){e.m_colliders[0]->setIgnoreCollisionCheck(e.m_colliders[1],true);e.m_colliders[1]->setIgnoreCollisionCheck(e.m_colliders[0],true);}
		e.m_ignored=true;
	}
	else
	{
		e.m_ignored=false;bool other=false;for(int i=0;i<m_entries.size();++i)if(m_entries[i].m_ignored&&
			((m_entries[i].m_colliders[0]==e.m_colliders[0]&&m_entries[i].m_colliders[1]==e.m_colliders[1])||
			 (m_entries[i].m_colliders[1]==e.m_colliders[0]&&m_entries[i].m_colliders[0]==e.m_colliders[1])))other=true;
		if(!other){e.m_colliders[0]->setIgnoreCollisionCheck(e.m_colliders[1],false);e.m_colliders[1]->setIgnoreCollisionCheck(e.m_colliders[0],false);}
	}
}
btConstraintStatus btPhysXRevoluteFactory::create(const btConstraintDescription& d)
{
	btConstraintStatus s=canCreate(d);if(!s.isOk())return s;
	btPhysXRevoluteEndpoint e[2];s=resolveDescription(d,e);if(!s.isOk())return s;
	Entry n={};n.m_id=d.m_id;n.m_refs[0]=d.m_objects[0];n.m_refs[1]=d.m_objects[1];n.m_colliders[0]=e[0].collider();n.m_colliders[1]=e[1].collider();
	if(e[0].m_multiBody||e[1].m_multiBody)
	{
		n.m_multi=new btPhysXMultiBodyRevoluteConstraint(e[0],e[1],btTransform::getIdentity(),btTransform::getIdentity());n.m_state=n.m_multi;
	}
	else
	{
		if(e[0].m_rigidBody&&e[1].m_rigidBody)n.m_rigid=new btPhysXRevoluteConstraint(*e[0].m_rigidBody,*e[1].m_rigidBody,btTransform::getIdentity(),btTransform::getIdentity());
		else if(e[0].m_rigidBody)n.m_rigid=new btPhysXRevoluteConstraint(*e[0].m_rigidBody,btTransform::getIdentity(),btTransform::getIdentity());
		else n.m_rigid=new btPhysXRevoluteConstraint(btTransform::getIdentity(),*e[1].m_rigidBody,btTransform::getIdentity());
		n.m_state=static_cast<btPhysXRevoluteConstraint*>(n.m_rigid);
	}
	s=n.m_state->readDescription(d);if(!s.isOk()){delete n.m_multi;delete n.m_rigid;return s;}
	if(n.m_rigid){n.m_rigid->setBreakingImpulseThreshold(SIMD_INFINITY);m_world.addConstraint(n.m_rigid,false);}
	else m_multiWorld->addMultiBodyConstraint(n.m_multi);
	m_entries.push_back(n);updateCollision(m_entries[m_entries.size()-1],d.m_common.m_collisionEnabled);return btConstraintStatus();
}
void btPhysXRevoluteFactory::remove(uint64_t id)
{
	for(int i=0;i<m_entries.size();++i)if(m_entries[i].m_id==id)
	{
		Entry& e=m_entries[i];updateCollision(e,true);
		if(e.m_rigid)m_world.removeConstraint(e.m_rigid);else m_multiWorld->removeMultiBodyConstraint(e.m_multi);
		delete e.m_multi;delete e.m_rigid;m_entries.removeAtIndex(i);return;
	}
}
void btPhysXRevoluteFactory::removeObject(const btConstraintObjectRef& r)
{for(int i=m_entries.size()-1;i>=0;--i)if(m_entries[i].m_refs[0]==r||m_entries[i].m_refs[1]==r)remove(m_entries[i].m_id);}
btConstraintStatus btPhysXRevoluteFactory::update(uint64_t id,const btConstraintDescription& d)
{
	for(int i=0;i<m_entries.size();++i)if(m_entries[i].m_id==id)
	{
		Entry& e=m_entries[i];if(d.m_id!=id||d.m_objects.size()!=2||!(d.m_objects[0]==e.m_refs[0])||!(d.m_objects[1]==e.m_refs[1]))return invalid("Revolute update cannot change identity or endpoints");
		btConstraintStatus s=e.m_state->readDescription(d);if(!s.isOk())return s;
		updateCollision(e,d.m_common.m_collisionEnabled);return s;
	}
	return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE,"Revolute id not found");
}
btPhysXRevoluteState* btPhysXRevoluteFactory::find(uint64_t id) const
{for(int i=0;i<m_entries.size();++i)if(m_entries[i].m_id==id)return m_entries[i].m_state;return 0;}

btConstraintStatus btPhysXRevoluteState::setActorToCom(int endpoint,const btTransform& transform)
{
    if(endpoint<0||endpoint>1||!validTransform(transform))return invalid("invalid actor-to-COM frame");
    m_endpoints[endpoint].m_actorToCom=transform;
    if(m_common.m_autoWake)m_endpoints[endpoint].wake();
    return m_status=btConstraintStatus();
}

void btPhysXRevoluteConstraint::onPhysXActorsChanged(btRigidBody* a, btRigidBody* b, const btTransform* frames)
{
    m_endpoints[0].m_rigidBody = a;
    m_endpoints[1].m_rigidBody = b;
    for (int i = 0; i < 2; ++i) m_endpoints[i].m_actorToCom = frames[i];
    m_rowCount = 0;
    m_angleInitialized = false;
    for (int i = 0; i < 2; ++i)
        if ((i ? b : a) && m_frames[i].m_space == BT_CONSTRAINT_WORLD_FRAME)
            m_frames[i].m_space = BT_CONSTRAINT_ACTOR_FRAME;
    m_status = btConstraintStatus();
}

void btPhysXRevoluteConstraint::onPhysXOriginShift(const btVector3& shift)
{
    for (int i = 0; i < 2; ++i)
        if (m_frames[i].m_space == BT_CONSTRAINT_WORLD_FRAME ||
            &(i ? getRigidBodyB() : getRigidBodyA()) == &getFixedBody())
            m_frames[i].m_transform.getOrigin() -= shift;
}
