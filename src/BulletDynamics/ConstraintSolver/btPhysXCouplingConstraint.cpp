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

// PhysX 5.6.1 ExtGearJoint.cpp and ExtRackAndPinionJoint.cpp.
#include "btPhysXCouplingConstraint.h"
#include "btPhysXD6Constraint.h"
#include "BulletDynamics/Featherstone/btPhysXArticulation.h"
#include "btPhysXJointPayload.h"
#include "btPhysXOrdinaryJointArchive.h"
#include "btPhysXPrismaticConstraint.h"
#include "btPhysXRevoluteConstraint.h"
#include <cmath>

namespace
{
btConstraintStatus invalid(const char* message)
{
    return btConstraintStatus(BT_CONSTRAINT_INVALID_PARAMETER,message);
}

btScalar wrappedTravel(btScalar current, btScalar previous)
{
    // Native updateError calls angleDiff(current, previous).
    const float pi = float(SIMD_PI), twoPi = float(SIMD_2_PI);
    const float difference = std::fmod(float(previous)-float(current)+pi,twoPi)-pi;
    return difference < -pi ? difference+twoPi : difference;
}

btScalar coordinate(const btTypedConstraint& reference,bool angular)
{
    if (reference.getConstraintType()==PHYSX_D6_CONSTRAINT_TYPE)
    {
        const auto& joint=static_cast<const btPhysXD6Constraint&>(reference);
        return angular ? joint.getCouplingAngle() : joint.getRelativeTransform().getOrigin().x();
    }
    if (angular) return static_cast<const btPhysXRevoluteConstraint&>(reference).getCouplingAngle();
    return static_cast<const btPhysXPrismaticConstraint&>(reference).getPosition();
}

int signFor(const btTypedConstraint& reference,const btRigidBody& a,const btRigidBody& b)
{
    if (&reference.getRigidBodyA()==&a || &reference.getRigidBodyA()==&b) return -1;
    if (&reference.getRigidBodyB()==&a || &reference.getRigidBodyB()==&b) return 1;
    return 0;
}
}

btPhysXCouplingConstraint::btPhysXCouplingConstraint(btTypedConstraintType type,
    btRigidBody& a,btRigidBody& b,const btTransform& fa,const btTransform& fb,btScalar ratio)
    :btPhysXOrdinaryRigidJoint(type,a,b,fa,fb),m_references{nullptr,nullptr},
     m_referenceIds{0,0},m_trees{0,0},m_children{-1,-1},m_treeSigns{0,0},m_treeVersions{0,0},m_ratio(ratio),m_rackPosition(0),m_rackAngle(0),m_factoryBound(false)
{
    resetPhase();
}

void btPhysXCouplingConstraint::resetPhase()
{
    m_initialized=false;
    m_previous[0]=m_previous[1]=m_travel[0]=m_travel[1]=0;
}
btConstraintStatus btPhysXCouplingConstraint::setRatio(btScalar ratio)
{
    if (!btConstraintScalarFinite(ratio)) return invalid("invalid coupling ratio");
    m_ratio=ratio;
    resetPhase();
    wakeEndpoints();
    return m_status=btConstraintStatus();
}

btConstraintStatus btPhysXCouplingConstraint::setReferences(btTypedConstraint* first,
    btTypedConstraint* second,uint64_t firstId,uint64_t secondId)
{
    if (m_factoryBound)
        return invalid("recreate a factory-owned coupling to change its references");
    btTypedConstraint* joints[]={first,second};
    const uint64_t ids[]={firstId,secondId};
    for (int i=0;i<2;++i)
    {
        if (!joints[i])
        {
            if (ids[i]) return invalid("null coupling reference has a nonzero ID");
            continue;
        }
        const btTypedConstraintType required=rack() && i==1 ?
            PHYSX_PRISMATIC_CONSTRAINT_TYPE : PHYSX_REVOLUTE_CONSTRAINT_TYPE;
        const int type=joints[i]->getConstraintType();
        if ((type!=required && type!=PHYSX_D6_CONSTRAINT_TYPE) || !signFor(*joints[i],getRigidBodyA(),getRigidBodyB()))
            return invalid("invalid coupling coordinate joint or disconnected endpoint");
    }
    for (int i=0;i<2;++i)
    {
        m_trees[i]=0;
        m_children[i]=-1;
        m_treeSigns[i]=0;
        m_treeVersions[i]=0;
        m_references[i]=joints[i];
        m_referenceIds[i]=ids[i];
    }
    resetPhase();
    wakeEndpoints();
    return m_status=btConstraintStatus();
}

btConstraintStatus btPhysXRackAndPinionConstraint::setData(unsigned rackTeeth,
    unsigned pinionTeeth,btScalar rackLength)
{
    if (!rackTeeth || !pinionTeeth || !(rackLength>0) || !btConstraintScalarFinite(rackLength))
        return invalid("invalid rack teeth, pinion teeth, or rack length");
    return setRatio(btScalar(double(SIMD_2_PI)*rackTeeth/(double(rackLength)*pinionTeeth)));
}

void btPhysXCouplingConstraint::buildRows(const btTransform& a,const btTransform& b,
    btPhysXTgsJointRows& rows) const
{
    btScalar angle[2]={0,0};
    int sign[2]={0,0};
    if ((m_references[0] || m_trees[0]) && (m_references[1] || m_trees[1]))
    {
        angle[0]=readCoordinate(0,true);
        if (!rack()) angle[1]=-readCoordinate(1,true);
        // Repeated prep at the same pose contributes zero travel. Coordinates
        // come from current geometry even when the referenced joint runs later.
        for (int i=0;i<2;++i)
        {
            sign[i]=m_trees[i] ? m_treeSigns[i] : signFor(*m_references[i],getRigidBodyA(),getRigidBodyB());
            if (m_initialized) m_travel[i]=float(m_travel[i])+float(wrappedTravel(angle[i],m_previous[i]));
            m_previous[i]=angle[i];
        }
        if (rack())
        {
            m_rackPosition=sign[1]*readCoordinate(1,false);
            m_rackAngle=sign[0]*m_travel[0];
        }
        m_initialized=true;
    }

    rows.m_anchorA=rows.m_anchorB=b.getOrigin();
    const btVector3 axisA=a.getBasis().getColumn(0),axisB=b.getBasis().getColumn(0);
    btPhysXTgs1DRow row;
    row.m_angular=true;
    row.m_outputForce=true;
    if (rack())
    {
        const btVector3 delta=b.getOrigin()-a.getOrigin();
        const btVector3 tangent=axisA.cross(delta);
        const btScalar projection=tangent.dot(axisB);
        const btScalar epsilon=btScalar(.001);
        const btScalar direction=(delta.length2()>epsilon*epsilon && tangent.length2()>epsilon*epsilon &&
            btFabs(projection)>epsilon && projection<0) ? -1 : 1;
        row.m_angularA=axisA;
        row.m_linearB=-axisB*(m_ratio*direction);
        row.m_geometricError=-direction*m_rackPosition*m_ratio-m_rackAngle;
    }
    else
    {
        row.m_angularA=axisA*m_ratio;
        row.m_angularB=axisB;
        row.m_geometricError=-(sign[0]*m_travel[0]*m_ratio-sign[1]*m_travel[1]);
    }
    rows.m_rows.push_back(row);
}

btConstraintStatus btPhysXCouplingConstraint::validateDescription(const btConstraintDescription& d)
{
    const bool isRack=d.m_category==BT_CONSTRAINT_CATEGORY_RACK_AND_PINION;
    const bool hasRackCache=isRack && d.m_payloadVersion==3;
    if ((!hasRackCache && d.m_payloadVersion!=2) ||
        (!isRack && d.m_category!=BT_CONSTRAINT_CATEGORY_GEAR))
        return btConstraintStatus(BT_CONSTRAINT_INVALID_FORMAT,"invalid coupling payload version");
    // The ordinary rigid validator checks frames/common data and prohibits
    // reference lists by default. Couplings validate their two slots here.
    const btConstraintStatus common=validateRigidDescription(d,true);
    if (!common.isOk()) return common;
    btPhysXJointPayload::Reader reader(d.m_payload);
    const int flags=reader.byte();
    if (flags>15 || d.m_constraintReferences.size()!=((flags&4?1:0)+(flags&8?1:0)))
        return invalid("invalid coupling reference slots");
    for (int i=0;i<d.m_constraintReferences.size();++i)
        if (!d.m_constraintReferences[i] || d.m_constraintReferences[i]==d.m_id)
            return invalid("invalid coupling reference ID");
    for (int i=0;i<(hasRackCache?7:5);++i) reader.scalar();
    return reader.finished() ? btConstraintStatus() : invalid("invalid coupling payload");
}

btConstraintStatus btPhysXCouplingConstraint::bindReferences(const btConstraintDescription& d,
    const btPhysXOrdinaryJointFactory& factory)
{
    const btConstraintStatus status=validateDescription(d);
    if (!status.isOk()) return status;
    const int flags=d.m_payload[0];
    uint64_t ids[2]={0,0};
    btTypedConstraint* joints[2]={nullptr,nullptr};
    for (int i=0,index=0;i<2;++i)
        if (flags&(4<<i))
        {
            ids[i]=d.m_constraintReferences[index++];
            joints[i]=factory.find(ids[i]);
            if (!joints[i]) return invalid("missing coupling coordinate joint");
        }
    const btConstraintStatus bound=setReferences(joints[0],joints[1],ids[0],ids[1]);
    m_factoryBound=bound.isOk();
    return bound;
}

btConstraintStatus btPhysXCouplingConstraint::writeDescription(uint64_t id,const btConstraintObjectRef& a,
    const btConstraintObjectRef& b,btConstraintDescription& out) const
{
    if (m_trees[0] || m_trees[1]) return invalid("tree coordinates require the coupling phase archive");
    btConstraintDescription d;
    d.m_id=id; d.m_category=rack()?BT_CONSTRAINT_CATEGORY_RACK_AND_PINION:BT_CONSTRAINT_CATEGORY_GEAR;
    d.m_objects.push_back(a); d.m_objects.push_back(b);
    d.m_frameA=m_frames[0]; d.m_frameB=m_frames[1]; d.m_common=m_common; d.m_payloadVersion=rack()?3:2;
    int flags=(m_broken?1:0)|(m_initialized?2:0);
    for (int i=0;i<2;++i)
        if (m_references[i])
        {
            if (!m_referenceIds[i]) return invalid("serializing a coupling requires stable reference IDs");
            d.m_constraintReferences.push_back(m_referenceIds[i]);
            flags|=4<<i;
        }
    d.m_payload.push_back(static_cast<unsigned char>(flags));
    using btPhysXJointPayload::put;
    put(d.m_payload,m_ratio);
    for (int i=0;i<2;++i) {put(d.m_payload,m_previous[i]); put(d.m_payload,m_travel[i]);}
    if (rack())
    {
        put(d.m_payload,m_rackPosition);
        put(d.m_payload,m_rackAngle);
    }
    const btConstraintStatus status=validateDescription(d);
    if (status.isOk()) out=d;
    return status;
}

btConstraintStatus btPhysXCouplingConstraint::readDescription(const btConstraintDescription& d)
{
    const btConstraintStatus status=validateDescription(d);
    if (!status.isOk()) return status;
    if (m_trees[0] || m_trees[1]) return invalid("tree coordinates require the coupling phase archive");
    if ((d.m_category==BT_CONSTRAINT_CATEGORY_RACK_AND_PINION)!=rack())
        return invalid("coupling description category mismatch");
    const int flags=d.m_payload[0];
    for (int i=0,index=0;i<2;++i)
    {
        const uint64_t id=(flags&(4<<i)) ? d.m_constraintReferences[index++] : 0;
        if (id!=m_referenceIds[i]) return invalid("bind coupling references before restoring phase");
    }
    btPhysXJointPayload::Reader reader(d.m_payload);
    reader.byte();
    m_ratio=reader.scalar();
    for (int i=0;i<2;++i) {m_previous[i]=reader.scalar(); m_travel[i]=reader.scalar();}
    // Version 2 has no separate cache. When both references are live the
    // common row preparation reconstructs it from the saved angle tracker.
    m_rackPosition=d.m_payloadVersion==3 ? reader.scalar() : btScalar(0);
    m_rackAngle=d.m_payloadVersion==3 ? reader.scalar() : btScalar(0);
    m_broken=(flags&1)!=0; m_initialized=(flags&2)!=0;
    m_frames[0]=d.m_frameA; m_frames[1]=d.m_frameB; m_common=d.m_common;
    wakeEndpoints();
    return m_status=btConstraintStatus();
}

btScalar btPhysXCouplingConstraint::readCoordinate(int slot, bool angular) const
{
    if (!m_trees[slot]) return coordinate(*m_references[slot], angular);
    const btPhysXArticulation& tree = *m_trees[slot];
    const int offset = tree.getInboundJoint(m_children[slot])->m_dofOffset;
    return tree.getState().m_jointPosition[offset];
}

bool btPhysXCouplingConstraint::getPhysXTgsJointRows(btPhysXTgsJointRows& rows)
{
    for (int i=0; i<2; ++i)
        if (m_trees[i] && m_treeVersions[i] != m_trees[i]->getDefinitionVersion())
        {
            m_status = btConstraintStatus(BT_CONSTRAINT_STALE_FRAME,"rebind changed tree coordinate",i);
            return false;
        }
    return btPhysXOrdinaryRigidJoint::getPhysXTgsJointRows(rows);
}

void btPhysXCouplingConstraint::writePhaseHeader(btAlignedObjectArray<unsigned char>& bytes) const
{
    bytes.clear();
    const char magic[] = "BTPXCP01";
    for (int i=0;i<8;++i) bytes.push_back(magic[i]);
    bytes.push_back(rack() ? 1 : 0);
    for (int i=0;i<2;++i)
    {
        const uint64_t child = uint64_t(m_children[i])+1;
        for (int j=0;j<8;++j) bytes.push_back(static_cast<unsigned char>(m_referenceIds[i] >> (8*j)));
        for (int j=0;j<4;++j) bytes.push_back(static_cast<unsigned char>(child >> (8*j)));
        const int sign = m_trees[i] ? m_treeSigns[i] : m_references[i] ? signFor(*m_references[i],getRigidBodyA(),getRigidBodyB()) : 0;
        bytes.push_back(static_cast<unsigned char>(sign+1));
    }
}

btConstraintStatus btPhysXCouplingConstraint::saveCouplingPhase(btAlignedObjectArray<unsigned char>& bytes) const
{
    if (!m_referenceIds[0] || !m_referenceIds[1]) return invalid("two stable coordinate IDs required");
    writePhaseHeader(bytes);
    bytes.push_back((m_initialized ? 1 : 0) | (m_broken ? 2 : 0));
    using btPhysXJointPayload::put;
    put(bytes,m_ratio);
    for (int i=0;i<2;++i) { put(bytes,m_previous[i]); put(bytes,m_travel[i]); }
    put(bytes,m_rackPosition);
    put(bytes,m_rackAngle);
    return btConstraintStatus();
}

btConstraintStatus btPhysXCouplingConstraint::restoreCouplingPhase(const btAlignedObjectArray<unsigned char>& bytes)
{
    if (!m_referenceIds[0] || !m_referenceIds[1]) return invalid("bind both coordinate IDs first");
    btAlignedObjectArray<unsigned char> header;
    writePhaseHeader(header);
    btPhysXJointPayload::Reader reader(bytes);
    for (int i=0;i<header.size();++i)
        if (reader.byte()!=header[i]) return invalid("wrong coupling version, category, coordinate or sign");
    const int flags=reader.byte();
    btScalar values[7];
    for (int i=0;i<7;++i) values[i]=reader.scalar();
    if (flags>3 || !reader.finished()) return invalid("invalid coupling phase");
    m_initialized=(flags&1)!=0;
    m_broken=(flags&2)!=0;
    m_ratio=values[0];
    for (int i=0;i<2;++i) { m_previous[i]=values[1+2*i]; m_travel[i]=values[2+2*i]; }
    m_rackPosition=values[5];
    m_rackAngle=values[6];
    wakeEndpoints();
    return m_status=btConstraintStatus();
}
