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
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS ''AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// Copyright (c) 2008-2025 NVIDIA Corporation. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.  

// PhysX 5.6.1 ExtPrismaticJoint rigid-body category adapted to Bullet bodies.
#include "btPhysXPrismaticConstraint.h"
#include "btPhysXJointGeometry.h"
#include <cstring>
#include <limits>

namespace {
btConstraintStatus invalid(const char* text)
{ return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER, text); }
bool finite(const btVector3& v)
{ return btConstraintScalarFinite(v.x()) && btConstraintScalarFinite(v.y()) && btConstraintScalarFinite(v.z()); }
bool validTransform(const btTransform& t)
{
    if (!finite(t.getOrigin())) return false;
    const btMatrix3x3& b=t.getBasis();
    for(int i=0;i<3;++i) {
        if(!finite(b[i])||btFabs(b[i].length2()-1)>btScalar(1e-4))return false;
        for(int j=0;j<i;++j)if(btFabs(b[i].dot(b[j]))>btScalar(1e-4))return false;
    }
    return btFabs(b.determinant()-1)<btScalar(1e-4);
}
}

btPhysXPrismaticParameters::btPhysXPrismaticParameters()
    : m_lower(-btScalar(std::numeric_limits<float>::max()/3.0f)),
      m_upper(btScalar(std::numeric_limits<float>::max()/3.0f)),
      m_restitution(0), m_bounceThreshold(2), m_stiffness(0), m_damping(0),
      m_limitEnabled(false) {}
btConstraintStatus btPhysXPrismaticParameters::validate() const
{
    if(!btConstraintScalarFinite(m_lower)||!btConstraintScalarFinite(m_upper)||
       m_lower>m_upper||!btConstraintScalarFinite(m_upper-m_lower))
        return invalid("invalid Prismatic limit pair");
    if(!btConstraintScalarFinite(m_restitution)||m_restitution<0||m_restitution>1||
       !btConstraintScalarFinite(m_bounceThreshold)||m_bounceThreshold<0||
       !btConstraintScalarFinite(m_stiffness)||m_stiffness<0||
       !btConstraintScalarFinite(m_damping)||m_damping<0)
        return invalid("invalid Prismatic limit response");
    return btConstraintStatus();
}
btPhysXPrismaticRow::btPhysXPrismaticRow()
    : m_linearA(0,0,0),m_angularA(0,0,0),m_linearB(0,0,0),m_angularB(0,0,0),
      m_anchorA(0,0,0),m_anchorB(0,0,0),
      m_error(0),m_lower(-SIMD_INFINITY),m_upper(SIMD_INFINITY),m_stiffness(0),
      m_damping(0),m_restitution(0),m_bounceThreshold(0),m_angular(false),
      m_limit(false),m_soft(false) {}

void btPhysXJointGeometry::quaternionAxes(const btQuaternion& qa, const btQuaternion& qb,
    btVector3 angularAxes[3])
{
    const btVector3 va(qa.x(),qa.y(),qa.z()),vb(qb.x(),qb.y(),qb.z());
    const btScalar d=qa.w()*qb.w()-va.dot(vb);
    const btVector3 c=vb*qa.w()+va*qb.w();
    angularAxes[0]=(va*vb.x()+vb*va.x()+btVector3(d,c.z(),-c.y()))*btScalar(.5);
    angularAxes[1]=(va*vb.y()+vb*va.y()+btVector3(-c.z(),d,c.x()))*btScalar(.5);
    angularAxes[2]=(va*vb.z()+vb*va.z()+btVector3(c.y(),-c.x(),d))*btScalar(.5);
    if(qa.w()*qb.w()+va.dot(vb)==0)
        for(int i=0;i<3;++i)angularAxes[i][i]+=SIMD_EPSILON;
}
 
int btBuildPhysXPrismaticRows(const btTransform& a,const btTransform& b,
    const btVector3& comA,const btVector3& comB,
    const btPhysXPrismaticParameters& p,btPhysXPrismaticRow rows[7])
{
    if(!p.validate().isOk()||!validTransform(a)||!validTransform(b))return 0;
    for(int i=0;i<7;++i)rows[i]=btPhysXPrismaticRow();
    btQuaternion qa=a.getRotation(),qb=b.getRotation();
    if(qa.dot(qb)<0)qb=-qb; // PhysX neighborhood operator.
    const btQuaternion rel=qa.inverse()*qb;
    btVector3 angularAxes[3];
    btPhysXJointGeometry::quaternionAxes(qa, qb, angularAxes);
    // ConstraintHelper anchors both bodies at B's joint point before it
    // projects the separation onto the locked linear axes.
    const btVector3 ra=b.getOrigin()-comA,rb=b.getOrigin()-comB;
    const btVector3 separation=b.getOrigin()-a.getOrigin();
    const bool locked=p.m_limitEnabled&&p.m_lower>=p.m_upper;
    btVector3 lockedSeparation(0,0,0);
    for(int i=locked?0:1;i<3;++i) {
        const btVector3 axis=a.getBasis().getColumn(i);
        lockedSeparation+=axis*separation.dot(axis);
    }
    const btVector3 adjustedRa=ra-lockedSeparation;
    int count=0;
    // PhysX prepareLockedAxes mask 6 (Y,Z) or 7 (X,Y,Z).
    for(int axisIndex=locked?0:1;axisIndex<3;++axisIndex) {
        btPhysXPrismaticRow& r=rows[count++];
        const btVector3 axis=a.getBasis().getColumn(axisIndex);
        r.m_linearA=axis;r.m_linearB=-axis;
        r.m_angularA=adjustedRa.cross(axis);r.m_angularB=-rb.cross(axis);
        r.m_anchorA=b.getOrigin()-lockedSeparation;r.m_anchorB=b.getOrigin();
        r.m_error=-separation.dot(axis);
    }
    for(int i=0;i<3;++i) {
        btPhysXPrismaticRow& r=rows[count++];
        r.m_angularA=angularAxes[i];r.m_angularB=-angularAxes[i];
        r.m_anchorA=b.getOrigin()-lockedSeparation;r.m_anchorB=b.getOrigin();
        r.m_error=-rel[i];r.m_angular=true;
    }
    if(p.m_limitEnabled&&!locked) {
        const btScalar position=(a.inverse()*b.getOrigin()).x();
        const btVector3 x=a.getBasis().getColumn(0);
        const bool soft=p.m_stiffness>0||p.m_damping>0;
        // PhysX emits the upper row before the lower row.
        for(int side=0;side<2;++side) {
            const btScalar error=side==0?p.m_upper-position:position-p.m_lower;
            if(soft&&error>=0)continue;
            btPhysXPrismaticRow& r=rows[count++];
            const btVector3 axis=side==0?x:-x;
            r.m_linearA=axis;r.m_linearB=-axis;
            r.m_angularA=ra.cross(axis);r.m_angularB=-rb.cross(axis);
            r.m_anchorA=b.getOrigin();r.m_anchorB=b.getOrigin();
            r.m_error=error;r.m_lower=0;r.m_upper=SIMD_INFINITY;
            r.m_limit=true;r.m_soft=soft;
            r.m_stiffness=p.m_stiffness;r.m_damping=p.m_damping;
            r.m_restitution=p.m_restitution;r.m_bounceThreshold=p.m_bounceThreshold;
        }
    }
    return count;
}

btPhysXPrismaticConstraint::btPhysXPrismaticConstraint(btRigidBody& a, btRigidBody& b,
    const btTransform& fa, const btTransform& fb)
    : btPhysXOrdinaryRigidJoint(PHYSX_PRISMATIC_CONSTRAINT_TYPE, a, b, fa, fb)
{
}

btPhysXPrismaticConstraint::btPhysXPrismaticConstraint(btRigidBody& a,
    const btTransform& fa, const btTransform& fw)
    : btPhysXPrismaticConstraint(a, getFixedBody(), fa, fw)
{
    m_frames[1].m_space = BT_CONSTRAINT_WORLD_FRAME;
}

btPhysXPrismaticConstraint::btPhysXPrismaticConstraint(const btTransform& fw,
    btRigidBody& b, const btTransform& fb)
    : btPhysXPrismaticConstraint(getFixedBody(), b, fw, fb)
{
    m_frames[0].m_space = BT_CONSTRAINT_WORLD_FRAME;
}

btConstraintStatus btPhysXPrismaticConstraint::setParameters(const btPhysXPrismaticParameters& p)
{
    const btConstraintStatus status = p.validate();
    if (!status.isOk()) return status;
    m_parameters = p;
    wakeEndpoints();
    return m_status = btConstraintStatus();
}

btScalar btPhysXPrismaticConstraint::getPosition() const
{return (worldFrame(0).inverse()*worldFrame(1).getOrigin()).x();}
btScalar btPhysXPrismaticConstraint::getVelocity() const
{
    const btTransform a=worldFrame(0),b=worldFrame(1);
    const btVector3 axis=a.getBasis().getColumn(0);
    const btVector3 va=m_rbA.getLinearVelocity()+m_rbA.getAngularVelocity().cross(a.getOrigin()-m_rbA.getCenterOfMassPosition());
    const btVector3 vb=m_rbB.getLinearVelocity()+m_rbB.getAngularVelocity().cross(b.getOrigin()-m_rbB.getCenterOfMassPosition());
    return (vb-va).dot(axis);
}
void btPhysXPrismaticConstraint::buildRows(const btTransform& a, const btTransform& b,
    btPhysXTgsJointRows& out) const
{
    btPhysXPrismaticRow rows[7];
    const int count = btBuildPhysXPrismaticRows(a, b, m_rbA.getCenterOfMassPosition(),
        m_rbB.getCenterOfMassPosition(), m_parameters, rows);
    if (count) out.m_anchorA = rows[0].m_anchorA;
    for(int i=0;i<count;++i) {
        const btPhysXPrismaticRow& s=rows[i];btPhysXTgs1DRow r;
        r.m_linearA=s.m_linearA;r.m_linearB=s.m_linearB;
        r.m_angularA=s.m_angularA;r.m_angularB=s.m_angularB;
        r.m_hasAnchors=true;r.m_anchorA=out.m_anchorA;r.m_anchorB=out.m_anchorB;
        r.m_geometricError=s.m_error;r.m_minImpulse=s.m_lower;r.m_maxImpulse=s.m_upper;
        r.m_stiffness=s.m_stiffness;r.m_damping=s.m_damping;
        r.m_restitution=s.m_restitution;r.m_bounceThreshold=s.m_bounceThreshold;
        r.m_angular=s.m_angular;r.m_spring=s.m_soft;
        r.m_restitutionEnabled=s.m_limit&&!s.m_soft&&s.m_restitution>0;
        r.m_keepBias=s.m_limit&&!s.m_soft&&s.m_error>0;
        r.m_outputForce=true;r.m_equality=!s.m_limit;
        r.m_solveHint=r.m_equality?BT_TGS_HINT_EQUALITY:(s.m_limit&&!s.m_soft?BT_TGS_HINT_INEQUALITY:BT_TGS_HINT_NONE);
        out.m_rows.push_back(r);
    }
}

// Prismatic uses the existing portable graph codec. Payload bytes are category
// state; shared TGS options and actor offsets belong to the ordinary-joint archive.
btConstraintStatus btPhysXPrismaticConstraint::writeDescription(uint64_t id,
    const btConstraintObjectRef& a,const btConstraintObjectRef& b,btConstraintDescription& out) const
{
    btConstraintDescription d;d.m_id=id;d.m_category=BT_CONSTRAINT_CATEGORY_PRISMATIC;
    d.m_objects.push_back(a);d.m_objects.push_back(b);d.m_frameA=m_frames[0];d.m_frameB=m_frames[1];d.m_common=m_common;
    d.m_payloadVersion=1;d.m_payload.push_back(m_broken?1:0);d.m_payload.push_back(m_parameters.m_limitEnabled?1:0);
    const btScalar values[]={m_parameters.m_lower,m_parameters.m_upper,m_parameters.m_restitution,m_parameters.m_bounceThreshold,m_parameters.m_stiffness,m_parameters.m_damping};
    for(int i=0;i<6;++i){double v=double(values[i]);uint64_t bits;std::memcpy(&bits,&v,8);for(int j=0;j<8;++j)d.m_payload.push_back(static_cast<unsigned char>(bits>>(8*j)));}
    btConstraintStatus status=validateDescription(d);if(status.isOk())out=d;return status;
}
btConstraintStatus btPhysXPrismaticConstraint::validateDescription(const btConstraintDescription& d)
{
    if(d.m_category!=BT_CONSTRAINT_CATEGORY_PRISMATIC||d.m_payloadVersion!=1||d.m_payload.size()!=50||d.m_payload[0]>1||d.m_payload[1]>1)
        return btConstraintStatus(BT_CONSTRAINT_INVALID_FORMAT,"invalid Prismatic payload");
    const btConstraintStatus common = validateRigidDescription(d);
    if (!common.isOk()) return common;
    btPhysXPrismaticParameters p;btScalar* values[]={&p.m_lower,&p.m_upper,&p.m_restitution,&p.m_bounceThreshold,&p.m_stiffness,&p.m_damping};
    for(int i=0;i<6;++i){uint64_t bits=0;for(int j=0;j<8;++j)bits|=uint64_t(d.m_payload[2+8*i+j])<<(8*j);double v;std::memcpy(&v,&bits,8);*values[i]=btScalar(v);}
    return p.validate();
}
btConstraintStatus btPhysXPrismaticConstraint::readDescription(const btConstraintDescription& d)
{
    btConstraintStatus status=validateDescription(d);if(!status.isOk())return status;
    btPhysXPrismaticParameters p;p.m_limitEnabled=d.m_payload[1]!=0;
    btScalar* values[]={&p.m_lower,&p.m_upper,&p.m_restitution,&p.m_bounceThreshold,&p.m_stiffness,&p.m_damping};
    for(int i=0;i<6;++i){uint64_t bits=0;for(int j=0;j<8;++j)bits|=uint64_t(d.m_payload[2+8*i+j])<<(8*j);double v;std::memcpy(&v,&bits,8);*values[i]=btScalar(v);}
    m_frames[0]=d.m_frameA;m_frames[1]=d.m_frameB;m_parameters=p;m_common=d.m_common;m_broken=d.m_payload[0]!=0;
    wakeEndpoints();return m_status=btConstraintStatus();
}
