/* Opt-in PhysX Fixed category on Bullet MultiBody. Distributed under Bullet zlib. */
#include "btPhysXMultiBodyFixedConstraint.h"
#include "btMultiBodyLinkCollider.h"
#include "BulletDynamics/ConstraintSolver/btContactSolverInfo.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"

namespace
{
int island(const btPhysXFixedEndpoint& e)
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

btPhysXMultiBodyFixedConstraint::btPhysXMultiBodyFixedConstraint(const btPhysXFixedEndpoint& a,const btPhysXFixedEndpoint& b,
	const btTransform& fa,const btTransform& fb)
	:btMultiBodyConstraint(a.m_multiBody?a.m_multiBody:b.m_multiBody,
		a.m_multiBody?b.m_multiBody:a.m_multiBody,
		a.m_multiBody?a.m_link:b.m_link,
		(a.m_multiBody?b:a).m_multiBody?(a.m_multiBody?b:a).m_link:-1,
		0,false,MULTIBODY_CONSTRAINT_PHYSX_FIXED),
	 btPhysXFixedState(a.m_multiBody?a:b,a.m_multiBody?b:a,a.m_multiBody?fa:fb,a.m_multiBody?fb:fa)
{m_maxAppliedImpulse=SIMD_INFINITY;}
void btPhysXMultiBodyFixedConstraint::finalizeMultiDof()
{allocateJacobiansMultiDof();m_numDofsFinalized=m_jacSizeBoth;}
int btPhysXMultiBodyFixedConstraint::getIslandIdA() const{return island(m_endpoints[0]);}
int btPhysXMultiBodyFixedConstraint::getIslandIdB() const{return island(m_endpoints[1]);}
void btPhysXMultiBodyFixedConstraint::createConstraintRows(btMultiBodyConstraintArray& output,btMultiBodyJacobianData& data,const btContactSolverInfo& info)
{
	const int count=prepareFixed();m_numRows=count;if(!count)return;
	if(!btConstraintScalarFinite(info.m_timeStep)||info.m_timeStep<=0||!m_bodyA)
	{m_status=btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,"invalid Fixed solver step or endpoints");m_numRows=0;return;}
	finalizeMultiDof();for(int j=0;j<count;++j)m_data[j]=0;
	const int na=6+m_bodyA->getNumDofs(),nb=m_bodyB?6+m_bodyB->getNumDofs():0;
	const bool same=m_bodyB&&m_bodyA==m_bodyB;
	const btVector3 point=m_endpoints[1].frameWorld(m_frames[1]).getOrigin();
	for(int row=0;row<count;++row)
	{
		const btPhysXFixedRow& spec=m_rows[row];
		btAlignedObjectArray<btScalar> ja,ra,jb,rb;ja.resize(na);ra.resize(na);
		fillJacobian(m_bodyA,m_linkA,point,spec.m_linearA,spec.m_angularA,
			m_common.m_inverseMassScale[0],m_common.m_inverseInertiaScale[0],&ja[0],&ra[0],data);
		if(m_bodyB)
		{
			jb.resize(nb);rb.resize(nb);
			fillJacobian(m_bodyB,m_linkB,point,spec.m_linearB,spec.m_angularB,
				m_common.m_inverseMassScale[1],m_common.m_inverseInertiaScale[1],&jb[0],&rb[0],data);
		}
		btMultiBodySolverConstraint& s=output.expandNonInitializing();
		s.m_solverBodyIdA=data.m_fixedBodyId;
		s.m_solverBodyIdB=data.solverBodyId(m_endpoints[1].m_rigidBody,info.m_timeStep);
		fillMultiBodyConstraint(s,data,&ja[0],m_bodyB?&jb[0]:0,
			spec.m_angular?spec.m_angularA:btVector3(0,0,0),
			spec.m_angular?btVector3(0,0,0):spec.m_linearA,
			point,point,spec.m_error,info,-SIMD_INFINITY,SIMD_INFINITY,spec.m_angular);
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
		else if(m_endpoints[1].m_rigidBody)
		{
			btRigidBody* body=m_endpoints[1].m_rigidBody;
			s.m_linearResponseOffsetB=m_common.m_inverseMassScale[1]-1;
			s.m_angularComponentB=body->getInvInertiaTensorWorld()*spec.m_angularB*body->getAngularFactor()*m_common.m_inverseInertiaScale[1];
			w+=spec.m_linearB.dot(spec.m_linearB*body->getInvMass()*body->getLinearFactor()*m_common.m_inverseMassScale[1])+
				spec.m_angularB.dot(s.m_angularComponentB*body->getAngularFactor());
			v+=spec.m_linearB.dot(body->getLinearVelocity())+spec.m_angularB.dot(body->getAngularVelocity());
		}
		s.m_cfm=0;
		if(!btConstraintScalarFinite(w)||!btConstraintScalarFinite(v)||w<=SIMD_EPSILON)
		{s.m_lowerLimit=s.m_upperLimit=s.m_rhs=s.m_jacDiagABInv=0;continue;}
		s.m_jacDiagABInv=1/w;
		s.m_rhs=(-info.m_erp*spec.m_error/info.m_timeStep-info.m_damping*v)/w;
	}
}
void btPhysXMultiBodyFixedConstraint::onExtensionRowSolved(int index,btScalar impulse,btScalar dt)
{finishFixedRow(index,impulse,dt);}
