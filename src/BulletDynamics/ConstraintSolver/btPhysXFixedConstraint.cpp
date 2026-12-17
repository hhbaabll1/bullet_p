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
// Fixed row geometry adapted from PhysX 5.6.1 ExtFixedJoint.cpp and
// ExtConstraintHelper.h. Bullet remains the only runtime solver.
#include "btPhysXFixedConstraint.h"
#include "btPhysXTgsJointRows.h"
#include "btContactSolverInfo.h"
#include "BulletDynamics/Featherstone/btMultiBody.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btPhysXMultiBodyFixedConstraint.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Dynamics/btDiscreteDynamicsWorld.h"
#include "btConstraintSolver.h"
#include "LinearMath/btIDebugDraw.h"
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
	if(!btConstraintScalarFinite(c.m_breakForce)||!btConstraintScalarFinite(c.m_breakTorque)||c.m_breakForce<0||c.m_breakTorque<0)return invalid("invalid Fixed break thresholds");
	for(int i=0;i<2;++i)if(!btConstraintScalarFinite(c.m_inverseMassScale[i])||!btConstraintScalarFinite(c.m_inverseInertiaScale[i])||c.m_inverseMassScale[i]<0||c.m_inverseInertiaScale[i]<0)return invalid("invalid Fixed mass scale");
	return btConstraintStatus();
}
bool endpointDynamic(const btPhysXFixedEndpoint& e)
{ return e.m_multiBody||(e.m_rigidBody&&(!e.m_rigidBody->isStaticObject()||e.m_rigidBody->isKinematicObject())); }
void zeroFeedback(btJointFeedback& f)
{f.m_appliedForceBodyA.setZero();f.m_appliedForceBodyB.setZero();f.m_appliedTorqueBodyA.setZero();f.m_appliedTorqueBodyB.setZero();}
btConstraintStatus decode(const btConstraintDescription& d,bool& broken)
{
	if(d.m_category!=BT_CONSTRAINT_CATEGORY_FIXED||d.m_payloadVersion!=1||d.m_payload.size()!=2||d.m_payload[0]!=1||d.m_payload[1]>1)
		return btConstraintStatus(BT_CONSTRAINT_INVALID_FORMAT,"invalid Fixed payload");
	if(!d.m_id||d.m_objects.size()!=2||d.m_constraintReferences.size()!=0||d.m_objects[0]==d.m_objects[1]||!validFrame(d.m_frameA)||!validFrame(d.m_frameB))return invalid("invalid Fixed description");
	for(int i=0;i<2;++i)
	{
		const btConstraintObjectRef& r=d.m_objects[i];
		if(r.m_domain!=BT_CONSTRAINT_WORLD&&r.m_domain!=BT_CONSTRAINT_RIGID_BODY&&r.m_domain!=BT_CONSTRAINT_MULTIBODY_LINK)return invalid("invalid Fixed endpoint domain");
		if((r.m_domain==BT_CONSTRAINT_WORLD)!=(r.m_id==0)||(r.m_domain!=BT_CONSTRAINT_MULTIBODY_LINK&&r.m_link!=-1)||r.m_link< -1)return invalid("invalid Fixed endpoint identity");
	}
	broken=d.m_payload[1]!=0;return validateCommon(d.m_common);
}
void swapEndpointParameters(btConstraintDescription& d)
{
	btScalar mass=d.m_common.m_inverseMassScale[0],inertia=d.m_common.m_inverseInertiaScale[0];
	d.m_common.m_inverseMassScale[0]=d.m_common.m_inverseMassScale[1];
	d.m_common.m_inverseMassScale[1]=mass;
	d.m_common.m_inverseInertiaScale[0]=d.m_common.m_inverseInertiaScale[1];
	d.m_common.m_inverseInertiaScale[1]=inertia;
}
}

btTransform btPhysXFixedEndpoint::comWorld() const
{
	if(m_rigidBody)return m_rigidBody->getCenterOfMassTransform();
	if(m_multiBody)return m_link<0?m_multiBody->getBaseWorldTransform():m_multiBody->getLink(m_link).m_cachedWorldTransform;
	return btTransform::getIdentity();
}
btTransform btPhysXFixedEndpoint::frameWorld(const btConstraintLocalFrame& f) const
{return f.m_space==BT_CONSTRAINT_WORLD_FRAME?f.m_transform:comWorld()*(f.m_space==BT_CONSTRAINT_ACTOR_FRAME?m_actorToCom*f.m_transform:f.m_transform);}
btCollisionObject* btPhysXFixedEndpoint::collider() const
{return m_rigidBody?static_cast<btCollisionObject*>(m_rigidBody):m_multiBody?(m_link<0?m_multiBody->getBaseCollider():m_multiBody->getLink(m_link).m_collider):0;}
void btPhysXFixedEndpoint::wake() const
{if(m_rigidBody)m_rigidBody->activate(true);if(m_multiBody)m_multiBody->wakeUp();if(collider())collider()->activate(true);}
bool btPhysXFixedEndpoint::valid() const
{return !(m_rigidBody&&m_multiBody)&&(!m_multiBody?m_link==-1:(m_link>=-1&&m_link<m_multiBody->getNumLinks()))&&validTransform(m_actorToCom);}
bool btPhysXFixedEndpoint::sameObject(const btPhysXFixedEndpoint& o) const
{return m_rigidBody==o.m_rigidBody&&m_multiBody==o.m_multiBody&&m_link==o.m_link;}

void btBuildPhysXFixedRows(const btTransform& a,const btTransform& b,const btVector3& comA,const btVector3& comB,btPhysXFixedRow rows[6])
{
	btQuaternion qa=a.getRotation(),qb=b.getRotation();
	if(qa.dot(qb)<0)qb=-qb; // PhysX neighborhood operator; shortest quaternion representative.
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
	for(int i=0;i<3;++i)
	{
		btPhysXFixedRow& r=rows[i];const btVector3 axis=a.getBasis().getColumn(i);
		r.m_linearA=axis;r.m_linearB=-axis;r.m_angularA=ra.cross(axis);r.m_angularB=-rb.cross(axis);
		r.m_error=(a.getOrigin()-b.getOrigin()).dot(axis);r.m_angular=false;
	}
	for(int i=0;i<3;++i)
	{
		btPhysXFixedRow& r=rows[i+3];r.m_linearA.setZero();r.m_linearB.setZero();
		r.m_angularA=axes[i];r.m_angularB=-axes[i];r.m_error=-rel[i];r.m_angular=true;
	}
}

btPhysXFixedState::btPhysXFixedState(const btPhysXFixedEndpoint& a,const btPhysXFixedEndpoint& b,const btTransform& fa,const btTransform& fb)
	: m_linearImpulse(0,0,0),m_angularImpulse(0,0,0),m_jointOffset(0,0,0),m_rowCount(0),m_broken(false)
{
	m_endpoints[0]=a;m_endpoints[1]=b;m_frames[0].m_transform=fa;m_frames[1].m_transform=fb;
	m_common.m_outputForce=true;zeroFeedback(m_feedback);
}
btConstraintStatus btPhysXFixedState::setFrames(const btConstraintLocalFrame& a,const btConstraintLocalFrame& b)
{
	if(!validFrame(a)||!validFrame(b))return invalid("invalid Fixed frames");
	m_frames[0]=a;m_frames[1]=b;if(m_common.m_autoWake)for(int i=0;i<2;++i)m_endpoints[i].wake();return m_status=btConstraintStatus();
}
btConstraintStatus btPhysXFixedState::setCommonParameters(const btConstraintCommonParameters& c)
{
	btConstraintStatus s=validateCommon(c);if(!s.isOk())return s;
	m_common=c;if(c.m_autoWake)for(int i=0;i<2;++i)m_endpoints[i].wake();return m_status=btConstraintStatus();
}
void btPhysXFixedState::repair()
{m_broken=false;if(m_common.m_autoWake)for(int i=0;i<2;++i)m_endpoints[i].wake();}
int btPhysXFixedState::prepareFixed()
{
	m_rowCount=0;m_linearImpulse.setZero();m_angularImpulse.setZero();zeroFeedback(m_feedback);
	if(!m_endpoints[0].valid()||!m_endpoints[1].valid()||m_endpoints[0].sameObject(m_endpoints[1])||(!endpointDynamic(m_endpoints[0])&&!endpointDynamic(m_endpoints[1])))
	{m_status=invalid("invalid Fixed endpoint pair");return 0;}
	if(!m_common.m_enabled||m_broken)return 0;
	const btTransform a=m_endpoints[0].frameWorld(m_frames[0]),b=m_endpoints[1].frameWorld(m_frames[1]);
	if(!validTransform(a)||!validTransform(b)){m_status=invalid("invalid Fixed geometry");return 0;}
	m_jointOffset=b.getOrigin()-m_endpoints[0].comWorld().getOrigin();
	btBuildPhysXFixedRows(a,b,m_endpoints[0].comWorld().getOrigin(),m_endpoints[1].comWorld().getOrigin(),m_rows);
	for(int i=0;i<6;++i)if(!finiteVector(m_rows[i].m_linearA)||!finiteVector(m_rows[i].m_angularA)||!btConstraintScalarFinite(m_rows[i].m_error))
	{m_status=invalid("invalid Fixed row");return 0;}
	m_status=btConstraintStatus();return m_rowCount=6;
}
void btPhysXFixedState::finishFixedRow(int i,btScalar impulse,btScalar dt)
{
	const btPhysXFixedRow& r=m_rows[i];m_linearImpulse+=r.m_linearA*impulse;m_angularImpulse+=r.m_angularA*impulse;
	if(m_common.m_outputForce)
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
void btPhysXFixedState::debugDrawFixed(btIDebugDraw* drawer) const
{if(drawer){drawer->drawTransform(m_endpoints[0].frameWorld(m_frames[0]),btScalar(.1));drawer->drawTransform(m_endpoints[1].frameWorld(m_frames[1]),btScalar(.1));}}
btConstraintStatus btPhysXFixedState::validateDescription(const btConstraintDescription& d)
{bool broken;return decode(d,broken);}
btConstraintStatus btPhysXFixedState::writeDescription(uint64_t id,const btConstraintObjectRef& a,const btConstraintObjectRef& b,btConstraintDescription& d) const
{
	btConstraintDescription n;n.m_id=id;n.m_category=BT_CONSTRAINT_CATEGORY_FIXED;n.m_objects.push_back(a);n.m_objects.push_back(b);
	n.m_frameA=m_frames[0];n.m_frameB=m_frames[1];n.m_common=m_common;n.m_payloadVersion=1;n.m_payload.push_back(1);n.m_payload.push_back(m_broken?1:0);
	btConstraintStatus s=validateDescription(n);if(!s.isOk())return s;
	d.m_objects.clear();d.m_constraintReferences.clear();d.m_payload.clear();d=n;return s;
}
btConstraintStatus btPhysXFixedState::readDescription(const btConstraintDescription& d)
{
	bool broken;btConstraintStatus s=decode(d,broken);if(!s.isOk())return s;
	m_frames[0]=d.m_frameA;m_frames[1]=d.m_frameB;m_common=d.m_common;m_broken=broken;
	if(m_common.m_autoWake)for(int i=0;i<2;++i)m_endpoints[i].wake();return m_status=btConstraintStatus();
}

btPhysXFixedConstraint::btPhysXFixedConstraint(btRigidBody& a,btRigidBody& b,const btTransform& fa,const btTransform& fb)
	:btTypedConstraint(PHYSX_FIXED_CONSTRAINT_TYPE,a,b),btPhysXFixedState(btPhysXFixedEndpoint(&a),btPhysXFixedEndpoint(&b),fa,fb){}
btPhysXFixedConstraint::btPhysXFixedConstraint(btRigidBody& a,const btTransform& fa,const btTransform& fw)
	:btTypedConstraint(PHYSX_FIXED_CONSTRAINT_TYPE,a),btPhysXFixedState(btPhysXFixedEndpoint(&a),btPhysXFixedEndpoint(),fa,fw){}
void btPhysXFixedConstraint::getInfo1(btConstraintInfo1* info)
{info->m_numConstraintRows=prepareFixed();info->nub=0;}
bool btPhysXFixedConstraint::getPhysXTgsJointRows(btPhysXTgsJointRows& out)
{
	out.m_owner=this;out.m_rows.clear();
	const int count=prepareFixed();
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
		btPhysXTgs1DRow r;
		r.m_linearA=m_rows[i].m_linearA;r.m_linearB=m_rows[i].m_linearB;
		r.m_angularA=m_rows[i].m_angularA;r.m_angularB=m_rows[i].m_angularB;
		r.m_geometricError=m_rows[i].m_error;r.m_angular=m_rows[i].m_angular;
		r.m_outputForce=true;r.m_solveHint=BT_TGS_HINT_EQUALITY;r.m_equality=true;out.m_rows.push_back(r);
	}
	return true;
}
void btPhysXFixedConstraint::getInfo2(btConstraintInfo2* info)
{
	for(int i=0;i<m_rowCount;++i)
	{
		const int o=i*info->rowskip;const btPhysXFixedRow& r=m_rows[i];
		for(int j=0;j<3;++j)
		{info->m_J1linearAxis[o+j]=r.m_linearA[j];info->m_J1angularAxis[o+j]=r.m_angularA[j];info->m_J2linearAxis[o+j]=r.m_linearB[j];info->m_J2angularAxis[o+j]=r.m_angularB[j];}
		info->m_constraintError[o]=-info->erp*r.m_error*info->fps;
		info->m_lowerLimit[o]=-SIMD_INFINITY;info->m_upperLimit[o]=SIMD_INFINITY;
	}
}
bool btPhysXFixedConstraint::finalizeExtensionRow(btSolverConstraint& r,int index,const btContactSolverInfo& info,const btSolverBody& a,const btSolverBody& b)
{
	r.m_linearResponseOffsetA=m_common.m_inverseMassScale[0]-1;r.m_linearResponseOffsetB=m_common.m_inverseMassScale[1]-1;
	r.m_angularComponentA=getRigidBodyA().getInvInertiaTensorWorld()*r.m_relpos1CrossNormal*getRigidBodyA().getAngularFactor()*m_common.m_inverseInertiaScale[0];
	r.m_angularComponentB=getRigidBodyB().getInvInertiaTensorWorld()*r.m_relpos2CrossNormal*getRigidBodyB().getAngularFactor()*m_common.m_inverseInertiaScale[1];
	const btScalar w=r.m_contactNormal1.dot(r.m_contactNormal1*a.internalGetInvMass()*m_common.m_inverseMassScale[0]*getRigidBodyA().getLinearFactor())+
		r.m_contactNormal2.dot(r.m_contactNormal2*b.internalGetInvMass()*m_common.m_inverseMassScale[1]*getRigidBodyB().getLinearFactor())+
		r.m_relpos1CrossNormal.dot(r.m_angularComponentA*getRigidBodyA().getAngularFactor())+r.m_relpos2CrossNormal.dot(r.m_angularComponentB*getRigidBodyB().getAngularFactor());
	const btScalar v=r.m_contactNormal1.dot(getRigidBodyA().getLinearVelocity()+a.m_externalForceImpulse)+r.m_contactNormal2.dot(getRigidBodyB().getLinearVelocity()+b.m_externalForceImpulse)+
		r.m_relpos1CrossNormal.dot(getRigidBodyA().getAngularVelocity()+a.m_externalTorqueImpulse)+r.m_relpos2CrossNormal.dot(getRigidBodyB().getAngularVelocity()+b.m_externalTorqueImpulse);
	const btScalar target=r.m_rhs;r.m_frictionIndex=index;r.m_cfm=0;
	if(!btConstraintScalarFinite(w)||!btConstraintScalarFinite(v)||w<=SIMD_EPSILON)
	{r.m_lowerLimit=r.m_upperLimit=r.m_rhs=r.m_jacDiagABInv=0;return true;}
	r.m_jacDiagABInv=1/w;r.m_rhs=(target-info.m_damping*v)/w;return true;
}
void btPhysXFixedConstraint::onExtensionRowSolved(int index,btScalar impulse,btScalar dt)
{
	finishFixedRow(index,impulse,dt);
	if (index==m_rowCount-1)
		publishPhysXRowFeedback(m_feedback,m_linearImpulse,m_angularImpulse-m_jointOffset.cross(m_linearImpulse),m_broken);
}
void btPhysXFixedConstraint::setParam(int,btScalar,int)
{m_status=btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"use Fixed frames and common parameters");}
btScalar btPhysXFixedConstraint::getParam(int,int) const
{return std::numeric_limits<btScalar>::quiet_NaN();}

btPhysXFixedFactory::btPhysXFixedFactory(btDiscreteDynamicsWorld& w,const btPhysXFixedResolver& r)
	:m_world(w),m_multiWorld(0),m_resolver(r){}
btPhysXFixedFactory::btPhysXFixedFactory(btMultiBodyDynamicsWorld& w,const btPhysXFixedResolver& r)
	:m_world(w),m_multiWorld(&w),m_resolver(r){}
btPhysXFixedFactory::~btPhysXFixedFactory()
{while(m_entries.size())remove(m_entries[m_entries.size()-1].m_id);}
btConstraintStatus btPhysXFixedFactory::resolveDescription(const btConstraintDescription& d,btPhysXFixedEndpoint (&e)[2]) const
{
	btConstraintStatus s=btPhysXFixedState::validateDescription(d);if(!s.isOk())return s;
	for(int i=0;i<2;++i)
	{
		if(d.m_objects[i].m_domain==BT_CONSTRAINT_WORLD)e[i]=btPhysXFixedEndpoint();
		else {s=m_resolver.resolve(d.m_objects[i],e[i]);if(!s.isOk())return s;}
		if(!e[i].valid())return invalid("resolver returned invalid Fixed endpoint");
		if((d.m_objects[i].m_domain==BT_CONSTRAINT_WORLD&&(e[i].m_rigidBody||e[i].m_multiBody))||
			(d.m_objects[i].m_domain==BT_CONSTRAINT_RIGID_BODY&&(!e[i].m_rigidBody||e[i].m_multiBody))||
			(d.m_objects[i].m_domain==BT_CONSTRAINT_MULTIBODY_LINK&&(!e[i].m_multiBody||e[i].m_rigidBody||e[i].m_link!=d.m_objects[i].m_link)))return invalid("Fixed endpoint type mismatch");
		if(e[i].m_multiBody)
		{
			if(!m_multiWorld)return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"MultiBody world required");
			bool found=false;for(int j=0;j<m_multiWorld->getNumMultibodies();++j)if(m_multiWorld->getMultiBody(j)==e[i].m_multiBody){found=true;break;}
			if(!found)return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE,"endpoint MultiBody is not in world");
			// Bullet's island dispatcher identifies a MultiBody constraint through
			// its link collider. Without one, the world silently skips the rows.
			if(!e[i].collider())return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"MultiBody Fixed endpoint needs a registered collider");
		}
		if(e[i].collider())
		{
			bool found=false;const btCollisionObjectArray& objects=m_world.getCollisionObjectArray();
			for(int j=0;j<objects.size();++j)if(objects[j]==e[i].collider()){found=true;break;}
			if(!found)return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE,"endpoint collider is not in world");
		}
	}
	if(e[0].sameObject(e[1])||(!endpointDynamic(e[0])&&!endpointDynamic(e[1])))return invalid("invalid Fixed endpoint pair");
	return btConstraintStatus();
}
btConstraintStatus btPhysXFixedFactory::canCreate(const btConstraintDescription& d) const
{
	if(find(d.m_id))return btConstraintStatus(BT_CONSTRAINT_DUPLICATE_ID,"Fixed id exists");
	btPhysXFixedEndpoint e[2];btConstraintStatus s=resolveDescription(d,e);if(!s.isOk())return s;
	const btConstraintSolverType type=m_world.getConstraintSolver()->getSolverType();
	if(type!=BT_SEQUENTIAL_IMPULSE_SOLVER&&type!=BT_MULTIBODY_SOLVER)return btConstraintStatus(BT_CONSTRAINT_UNSUPPORTED,"Fixed solver backend has no local-response hook");
	return btConstraintStatus();
}
void btPhysXFixedFactory::updateCollision(Entry& e,bool enabled)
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
btConstraintStatus btPhysXFixedFactory::create(const btConstraintDescription& d)
{
	btConstraintStatus s=canCreate(d);if(!s.isOk())return s;
	btPhysXFixedEndpoint e[2];s=resolveDescription(d,e);if(!s.isOk())return s;
	Entry n={};n.m_id=d.m_id;n.m_refs[0]=d.m_objects[0];n.m_refs[1]=d.m_objects[1];n.m_colliders[0]=e[0].collider();n.m_colliders[1]=e[1].collider();
	const bool swap=(e[1].m_multiBody&&!e[0].m_multiBody)||(e[1].m_rigidBody&&!e[0].m_rigidBody);n.m_swapped=swap;
	const btPhysXFixedEndpoint a=swap?e[1]:e[0],b=swap?e[0]:e[1];
	btConstraintDescription normalized=d;
	if(swap){btConstraintLocalFrame frame=normalized.m_frameA;normalized.m_frameA=normalized.m_frameB;normalized.m_frameB=frame;swapEndpointParameters(normalized);}
	if(a.m_multiBody)
	{
		n.m_multi=new btPhysXMultiBodyFixedConstraint(a,b,btTransform::getIdentity(),btTransform::getIdentity());n.m_state=n.m_multi;
	}
	else
	{
		if(b.m_rigidBody)n.m_rigid=new btPhysXFixedConstraint(*a.m_rigidBody,*b.m_rigidBody,btTransform::getIdentity(),btTransform::getIdentity());
		else n.m_rigid=new btPhysXFixedConstraint(*a.m_rigidBody,btTransform::getIdentity(),btTransform::getIdentity());
		n.m_state=static_cast<btPhysXFixedConstraint*>(n.m_rigid);
	}
	s=n.m_state->readDescription(normalized);if(!s.isOk()){delete n.m_multi;delete n.m_rigid;return s;}
	if(n.m_rigid){n.m_rigid->setBreakingImpulseThreshold(SIMD_INFINITY);m_world.addConstraint(n.m_rigid,false);}
	else m_multiWorld->addMultiBodyConstraint(n.m_multi);
	m_entries.push_back(n);updateCollision(m_entries[m_entries.size()-1],d.m_common.m_collisionEnabled);return btConstraintStatus();
}
void btPhysXFixedFactory::remove(uint64_t id)
{
	for(int i=0;i<m_entries.size();++i)if(m_entries[i].m_id==id)
	{
		Entry& e=m_entries[i];updateCollision(e,true);
		if(e.m_rigid)m_world.removeConstraint(e.m_rigid);else m_multiWorld->removeMultiBodyConstraint(e.m_multi);
		delete e.m_multi;delete e.m_rigid;m_entries.removeAtIndex(i);return;
	}
}
void btPhysXFixedFactory::removeObject(const btConstraintObjectRef& r)
{for(int i=m_entries.size()-1;i>=0;--i)if(m_entries[i].m_refs[0]==r||m_entries[i].m_refs[1]==r)remove(m_entries[i].m_id);}
btConstraintStatus btPhysXFixedFactory::update(uint64_t id,const btConstraintDescription& d)
{
	for(int i=0;i<m_entries.size();++i)if(m_entries[i].m_id==id)
	{
		Entry& e=m_entries[i];if(d.m_id!=id||d.m_objects.size()!=2||!(d.m_objects[0]==e.m_refs[0])||!(d.m_objects[1]==e.m_refs[1]))return invalid("Fixed update cannot change identity or endpoints");
		btConstraintDescription normalized=d;
		if(e.m_swapped){btConstraintLocalFrame frame=normalized.m_frameA;normalized.m_frameA=normalized.m_frameB;normalized.m_frameB=frame;swapEndpointParameters(normalized);}
		btConstraintStatus s=e.m_state->readDescription(normalized);if(!s.isOk())return s;
		updateCollision(e,d.m_common.m_collisionEnabled);return s;
	}
	return btConstraintStatus(BT_CONSTRAINT_MISSING_REFERENCE,"Fixed id not found");
}
btPhysXFixedState* btPhysXFixedFactory::find(uint64_t id) const
{for(int i=0;i<m_entries.size();++i)if(m_entries[i].m_id==id)return m_entries[i].m_state;return 0;}

btConstraintStatus btPhysXFixedState::setActorToCom(int endpoint,const btTransform& transform)
{
    if(endpoint<0||endpoint>1||!validTransform(transform))return invalid("invalid actor-to-COM frame");
    m_endpoints[endpoint].m_actorToCom=transform;
    if(m_common.m_autoWake)m_endpoints[endpoint].wake();
    return m_status=btConstraintStatus();
}

void btPhysXFixedConstraint::onPhysXActorsChanged(btRigidBody* a, btRigidBody* b, const btTransform* frames)
{
    m_endpoints[0].m_rigidBody = a;
    m_endpoints[1].m_rigidBody = b;
    for (int i = 0; i < 2; ++i) m_endpoints[i].m_actorToCom = frames[i];
    m_rowCount = 0;
    for (int i = 0; i < 2; ++i)
        if ((i ? b : a) && m_frames[i].m_space == BT_CONSTRAINT_WORLD_FRAME)
            m_frames[i].m_space = BT_CONSTRAINT_ACTOR_FRAME;
    m_status = btConstraintStatus();
}

void btPhysXFixedConstraint::onPhysXOriginShift(const btVector3& shift)
{
    for (int i = 0; i < 2; ++i)
        if (m_frames[i].m_space == BT_CONSTRAINT_WORLD_FRAME ||
            &(i ? getRigidBodyB() : getRigidBodyA()) == &getFixedBody())
            m_frames[i].m_transform.getOrigin() -= shift;
}
