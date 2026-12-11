/* Opt-in PhysX Revolute category on Bullet MultiBody. Distributed under Bullet zlib. */
#include "btPhysXMultiBodyRevoluteConstraint.h"
#include "btMultiBodyLinkCollider.h"
#include "BulletDynamics/ConstraintSolver/btContactSolverInfo.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"

namespace
{
int island(const btPhysXRevoluteEndpoint& e)
{btCollisionObject* c=e.collider();return c?c->getIslandTag():-1;}
void fillJacobian(btMultiBody* body,int link,const btVector3& point,
	const btVector3& linear,const btVector3& angular,btScalar linearScale,btScalar angularScale,
	btScalar* measurement,btScalar* response,btMultiBodyJacobianData& data)
{
	const int size=6+body->getNumDofs();
	const btVector3 origin=link<0?body->getBasePos():body->getLink(link).m_cachedWorldTransform.getOrigin();
	const btVector3 extra=angular-(point-origin).cross(linear);
	body->fillConstraintJacobianMultiDof(link,point,extra,linear,measurement,data.scratch_r,data.scratch_v,data.scratch_m);
	btAlignedObjectArray<btScalar> angularJac;angularJac.resize(size);
	body->fillConstraintJacobianMultiDof(link,point,angular,btVector3(0,0,0),&angularJac[0],data.scratch_r,data.scratch_v,data.scratch_m);
	for(int i=0;i<size;++i)response[i]=linearScale*measurement[i]+(angularScale-linearScale)*angularJac[i];
}
}

btPhysXMultiBodyRevoluteConstraint::btPhysXMultiBodyRevoluteConstraint(const btPhysXRevoluteEndpoint& a,const btPhysXRevoluteEndpoint& b,
	const btTransform& fa,const btTransform& fb)
	:btMultiBodyConstraint(a.m_multiBody?a.m_multiBody:b.m_multiBody,
		a.m_multiBody?b.m_multiBody:a.m_multiBody,
		a.m_multiBody?a.m_link:b.m_link,
		(a.m_multiBody?b:a).m_multiBody?(a.m_multiBody?b:a).m_link:-1,
		0,false,MULTIBODY_CONSTRAINT_PHYSX_REVOLUTE),
	 btPhysXRevoluteState(a,b,fa,fb)
{m_maxAppliedImpulse=SIMD_INFINITY;}
void btPhysXMultiBodyRevoluteConstraint::finalizeMultiDof()
{allocateJacobiansMultiDof();m_numDofsFinalized=m_jacSizeBoth;}
int btPhysXMultiBodyRevoluteConstraint::getIslandIdA() const{return island(m_endpoints[m_endpoints[0].m_multiBody?0:1]);}
int btPhysXMultiBodyRevoluteConstraint::getIslandIdB() const{return island(m_endpoints[m_endpoints[0].m_multiBody?1:0]);}
void btPhysXMultiBodyRevoluteConstraint::createConstraintRows(btMultiBodyConstraintArray& output,btMultiBodyJacobianData& data,const btContactSolverInfo& info)
{
	const int count=prepareRevolute();m_numRows=count;if(!count)return;
	if(!btConstraintScalarFinite(info.m_timeStep)||info.m_timeStep<=0||!m_bodyA)
	{m_status=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid Revolute solver step or endpoints");m_numRows=0;return;}
	finalizeMultiDof();for(int j=0;j<count;++j)m_data[j]=0;
	const int na=6+m_bodyA->getNumDofs(),nb=m_bodyB?6+m_bodyB->getNumDofs():0;
	const bool same=m_bodyB&&m_bodyA==m_bodyB;
	const int aIndex=m_endpoints[0].m_multiBody?0:1,bIndex=1-aIndex;
	const btVector3 pointA=m_endpoints[aIndex].frameWorld(m_frames[aIndex]).getOrigin();
	const btVector3 pointB=m_endpoints[bIndex].frameWorld(m_frames[bIndex]).getOrigin();
	for(int row=0;row<count;++row)
	{
		const btPhysXRevoluteRow& spec=m_rows[row];
		const btVector3 linearA=aIndex==0?spec.m_linearA:spec.m_linearB;
		const btVector3 angularA=aIndex==0?spec.m_angularA:spec.m_angularB;
		const btVector3 linearB=aIndex==0?spec.m_linearB:spec.m_linearA;
		const btVector3 angularB=aIndex==0?spec.m_angularB:spec.m_angularA;
		btAlignedObjectArray<btScalar> ja,ra,jb,rb;ja.resize(na);ra.resize(na);
		fillJacobian(m_bodyA,m_linkA,pointA,linearA,angularA,
			m_common.m_inverseMassScale[aIndex],m_common.m_inverseInertiaScale[aIndex],&ja[0],&ra[0],data);
		if(m_bodyB)
		{
			jb.resize(nb);rb.resize(nb);
			fillJacobian(m_bodyB,m_linkB,pointB,linearB,angularB,
				m_common.m_inverseMassScale[bIndex],m_common.m_inverseInertiaScale[bIndex],&jb[0],&rb[0],data);
		}
		btMultiBodySolverConstraint& s=output.expandNonInitializing();
		s.m_solverBodyIdA=data.m_fixedBodyId;
		s.m_solverBodyIdB=data.solverBodyId(m_endpoints[bIndex].m_rigidBody,info.m_timeStep);
		const btScalar driveScale=spec.m_drive&&m_parameters.m_driveLimitsAreForces?info.m_timeStep:btScalar(1);
		fillMultiBodyConstraint(s,data,&ja[0],m_bodyB?&jb[0]:0,
			spec.m_angular?angularA:btVector3(0,0,0),
			spec.m_angular?btVector3(0,0,0):linearA,
			pointA,pointB,spec.m_error,info,spec.m_lower*driveScale,spec.m_upper*driveScale,spec.m_angular);
		s.m_contactNormal1=linearA;s.m_contactNormal2=linearB;
		s.m_relpos1CrossNormal=angularA;s.m_relpos2CrossNormal=angularB;
		s.m_orgConstraint=this;s.m_orgDofIndex=row;
		btScalar w=0,v=0;btAlignedObjectArray<btScalar> response;response.resize(na);
		if(same)for(int i=0;i<na;++i)ra[i]+=rb[i];
		m_bodyA->calcAccelerationDeltasMultiDof(&ra[0],&response[0],data.scratch_r,data.scratch_v);
		for(int i=0;i<na;++i)
		{
			data.m_deltaVelocitiesUnitImpulse[s.m_jacAindex+i]=response[i];
			w+=ja[i]*response[i];v+=ja[i]*m_bodyA->getVelocityVector()[i];
		}
		if(m_bodyB)
		{
			if(!same){response.resize(nb);m_bodyB->calcAccelerationDeltasMultiDof(&rb[0],&response[0],data.scratch_r,data.scratch_v);}
			for(int i=0;i<nb;++i)
			{
				data.m_deltaVelocitiesUnitImpulse[s.m_jacBindex+i]=same?0:response[i];
				w+=jb[i]*response[i];v+=jb[i]*m_bodyB->getVelocityVector()[i];
			}
		}
		else if(m_endpoints[bIndex].m_rigidBody)
		{
			btRigidBody* body=m_endpoints[bIndex].m_rigidBody;
			s.m_linearResponseOffsetB=m_common.m_inverseMassScale[bIndex]-1;
			s.m_angularComponentB=body->getInvInertiaTensorWorld()*angularB*body->getAngularFactor()*m_common.m_inverseInertiaScale[bIndex];
			w+=linearB.dot(linearB*body->getInvMass()*body->getLinearFactor()*m_common.m_inverseMassScale[bIndex])+
				angularB.dot(s.m_angularComponentB*body->getAngularFactor());
			v+=linearB.dot(body->getLinearVelocity())+angularB.dot(body->getAngularVelocity());
		}
		s.m_cfm=0;
		if(!btConstraintScalarFinite(w)||!btConstraintScalarFinite(v)||w<=SIMD_EPSILON)
		{s.m_lowerLimit=s.m_upperLimit=s.m_rhs=s.m_jacDiagABInv=0;continue;}
		btConstraintStatus status=btCompletePhysXRevoluteRow(spec,w,v,info.m_timeStep,info.m_erp,info.m_damping,
			s.m_jacDiagABInv,s.m_rhs,s.m_cfm);
		if(!status.isOk()){m_status=status;s.m_lowerLimit=s.m_upperLimit=s.m_rhs=s.m_jacDiagABInv=0;}
	}
}
void btPhysXMultiBodyRevoluteConstraint::onExtensionRowSolved(int index,btScalar impulse,btScalar dt)
{finishRevoluteRow(index,impulse,dt);}
