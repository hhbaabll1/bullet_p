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
// PhysX 5.6.1 CPU 1D joint row semantics adapted for Bullet bodies.
#ifndef BT_PHYSX_JOINT_TGS_COMMON_H
#define BT_PHYSX_JOINT_TGS_COMMON_H

#include "btPhysXTgsJointRows.h"
#include "btConstraintExtension.h"

struct btPhysXTgsRowConstants
{
    btScalar biasScale, initialBias, velocityMultiplier, targetVelocity, maxBias;
    bool reportResiduals = false;
    btPhysXConstraintResidual residual;
    void recordResidual(bool position, btScalar deltaImpulse, btScalar multiplier);
    btPhysXTgsRowConstants() : biasScale(0), initialBias(0), velocityMultiplier(0), targetVelocity(0), maxBias(SIMD_INFINITY) {}
};

inline int btPhysXTgsRowKey(const btPhysXTgs1DRow& row)
{
    return row.m_angular && row.m_solveHint>=BT_TGS_HINT_EQUALITY ? row.m_solveHint-1024 : row.m_solveHint;
}

inline bool btPhysXTgsValidJointRow(const btPhysXTgs1DRow& row)
{
    bool valid=btConstraintScalarFinite(row.m_geometricError)&&btConstraintScalarFinite(row.m_velocityTarget)&&
        btConstraintScalarFinite(row.m_minImpulse)&&btConstraintScalarFinite(row.m_maxImpulse)&&row.m_minImpulse<=row.m_maxImpulse&&
        !(row.m_spring&&row.m_restitutionEnabled)&&(!row.m_accelerationSpring||row.m_spring)&&
        (row.m_solveHint==BT_TGS_HINT_NONE||row.m_solveHint==BT_TGS_HINT_SLERP_SPRING||
         row.m_solveHint==BT_TGS_HINT_ACCELERATION1||row.m_solveHint==BT_TGS_HINT_ACCELERATION2||
         row.m_solveHint==BT_TGS_HINT_ACCELERATION3||
         row.m_solveHint==BT_TGS_HINT_EQUALITY||row.m_solveHint==BT_TGS_HINT_INEQUALITY);
    for(int k=0;k<3;++k)valid=valid&&btConstraintScalarFinite(row.m_linearA[k])&&btConstraintScalarFinite(row.m_linearB[k])&&btConstraintScalarFinite(row.m_angularA[k])&&btConstraintScalarFinite(row.m_angularB[k]);
    return valid && (!row.m_hasAnchors || (btConstraintVectorFinite(row.m_anchorA) && btConstraintVectorFinite(row.m_anchorB))) &&
        btConstraintScalarFinite(row.m_stiffness) && row.m_stiffness >= 0 &&
        btConstraintScalarFinite(row.m_damping) && row.m_damping >= 0 &&
        btConstraintScalarFinite(row.m_restitution) && btConstraintScalarFinite(row.m_bounceThreshold);
}

inline bool btPreparePhysXTgsConstants(btPhysXTgsRowConstants& r, const btPhysXTgs1DRow& s,
    btScalar dt, btScalar h, btScalar lengthScale, btScalar erp, btScalar unit, btScalar threshold,
    btScalar dynamicSpeed, btScalar kinematicSpeed, bool extended, bool nativeFloatArithmetic)
{
    const btScalar speed=dynamicSpeed+kinematicSpeed;
    const btScalar bounce=-speed*s.m_restitution;
    const bool useBounce=s.m_restitutionEnabled&&-speed>s.m_bounceThreshold&&
        bounce*s.m_geometricError<=0&&bounce!=0;
    r.maxBias=s.m_spring?SIMD_INFINITY:useBounce?btScalar(0):
        (s.m_angular?btScalar(.75):(extended ? btScalar(1.5) : btScalar(15))*lengthScale)/dt;
    if(s.m_spring)
    {
        const btScalar alpha=h*(h*s.m_stiffness+s.m_damping);
        const btScalar denominator=btScalar(1)+alpha*(s.m_accelerationSpring?btScalar(1):unit);
        if(denominator==0||!btConstraintScalarFinite(denominator))return false;
        const btScalar x=btScalar(1)/denominator;
        const btScalar accelerationScale=s.m_accelerationSpring?(unit>threshold?btScalar(1)/unit:btScalar(0)):btScalar(1);
        r.biasScale=-x*s.m_stiffness*h*accelerationScale;
        r.velocityMultiplier=-x*alpha*accelerationScale;
        r.targetVelocity=x*h*s.m_damping*s.m_velocityTarget*accelerationScale;
    }
    else
    {
        r.biasScale=useBounce?btScalar(0):-erp/h;
        r.velocityMultiplier=-1;
        r.targetVelocity=useBounce?bounce:s.m_velocityTarget;
    }
    r.targetVelocity+=r.velocityMultiplier*kinematicSpeed;
    r.initialBias=r.biasScale*s.m_geometricError;
    if (nativeFloatArithmetic && !s.m_spring)
    {
        r.biasScale = useBounce ? 0.f : -float(erp) * (1.f / float(h));
        r.initialBias = float(r.biasScale) * float(s.m_geometricError);
        r.maxBias = useBounce ? 0.f : (s.m_angular ? .75f : 15.f * float(lengthScale)) * (1.f / float(dt));
    }
    return btConstraintScalarFinite(r.biasScale)&&btConstraintScalarFinite(r.velocityMultiplier)&&
        btConstraintScalarFinite(r.targetVelocity);
}

inline void btPhysXFinishJointFeedback(btPhysXTgsFeedback& feedback, const btVector3& offset,
    btScalar breakForce, btScalar breakTorque, btScalar dt)
{
    feedback.m_angularImpulse -= offset.cross(feedback.m_linearImpulse);
    feedback.m_broken = feedback.m_linearImpulse.length() > breakForce*dt ||
        feedback.m_angularImpulse.length() > breakTorque*dt;
}
#endif
