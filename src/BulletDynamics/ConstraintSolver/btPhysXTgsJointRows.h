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
#ifndef BT_PHYSX_TGS_JOINT_ROWS_H
#define BT_PHYSX_TGS_JOINT_ROWS_H

#include "LinearMath/btAlignedObjectArray.h"
#include "LinearMath/btVector3.h"

class btTypedConstraint;

// Values follow PxConstraintSolveHint, not a guess from impulse bounds.
enum btPhysXTgsSolveHint { BT_TGS_HINT_NONE=0, BT_TGS_HINT_ACCELERATION1=256, BT_TGS_HINT_SLERP_SPRING=258,
    BT_TGS_HINT_ACCELERATION2=512, BT_TGS_HINT_ACCELERATION3=768, BT_TGS_HINT_EQUALITY=2048,
    BT_TGS_HINT_INEQUALITY=2049 };
struct btPhysXTgsSettings
{
    btScalar m_minResponseThreshold;
    bool m_disablePreprocessing;
    btPhysXTgsSettings() : m_minResponseThreshold(0), m_disablePreprocessing(false) {}
};
// Sum of squared, velocity-normalized impulse changes in the last
// position and velocity sweeps, including rows without OUTPUT_FORCE.
struct btPhysXConstraintResidual
{
    btScalar positionIterationResidual, velocityIterationResidual;
    btPhysXConstraintResidual() : positionIterationResidual(0), velocityIterationResidual(0) {}
    void add(const btPhysXConstraintResidual& row)
    {
        positionIterationResidual += row.positionIterationResidual;
        velocityIterationResidual += row.velocityIterationResidual;
    }
};
struct btPhysXTgsFeedback
{
    btPhysXConstraintResidual m_residual;
    btVector3 m_linearImpulse, m_angularImpulse;
    btVector3 m_forceA, m_forceB, m_torqueA, m_torqueB;
    bool m_broken;
    btPhysXTgsFeedback() : m_linearImpulse(0,0,0), m_angularImpulse(0,0,0),
        m_forceA(0,0,0), m_forceB(0,0,0), m_torqueA(0,0,0), m_torqueB(0,0,0), m_broken(false) {}
};

// Both B Jacobians are signed: Jv = Ja*va + Jb*vb. This differs from the
// unsigned body-1 Jacobian in Px1DConstraint, which PhysX subtracts in solve.
struct btPhysXTgs1DRow
{
    BT_DECLARE_ALIGNED_ALLOCATOR();
    btVector3 m_linearA, m_angularA, m_linearB, m_angularB;
    // Some PhysX categories shift the locked-axis anchor, while their limit
    // rows retain the original joint anchor. Override per row when needed.
    btVector3 m_anchorA, m_anchorB;
    bool m_hasAnchors;
    btScalar m_geometricError, m_velocityTarget, m_minImpulse, m_maxImpulse;
    btScalar m_stiffness, m_damping, m_restitution, m_bounceThreshold;
    bool m_angular, m_spring, m_accelerationSpring, m_drive;
    bool m_restitutionEnabled, m_driveLimitIsForce;
    bool m_keepBias, m_equality, m_improvedSlerp;
    int m_solveHint;
    bool m_outputForce;
    btPhysXTgs1DRow()
        : m_linearA(0, 0, 0), m_angularA(0, 0, 0),
          m_linearB(0, 0, 0), m_angularB(0, 0, 0),
          m_anchorA(0, 0, 0), m_anchorB(0, 0, 0), m_hasAnchors(false),
          m_geometricError(0), m_velocityTarget(0),
          m_minImpulse(-SIMD_INFINITY), m_maxImpulse(SIMD_INFINITY),
          m_stiffness(0), m_damping(0), m_restitution(0), m_bounceThreshold(0),
          m_angular(false), m_spring(false), m_accelerationSpring(false),
          m_drive(false), m_restitutionEnabled(false),
          m_driveLimitIsForce(false), m_keepBias(false), m_equality(false), m_improvedSlerp(false), m_solveHint(BT_TGS_HINT_NONE), m_outputForce(false) {}
};

// A category adapter fills this before TGS backend preparation. Future joint
// categories implement btTypedConstraint::getPhysXTgsJointRows with this type.
struct btPhysXTgsJointRows
{
    BT_DECLARE_ALIGNED_ALLOCATOR();
    btTypedConstraint* m_owner;
    btVector3 m_anchorA, m_anchorB;
    btVector3 m_body0WorldOffset;
    btScalar m_breakForce, m_breakTorque;
    btScalar m_linearMassScaleA, m_linearMassScaleB;
    btScalar m_angularMassScaleA, m_angularMassScaleB;
    // Input from the TGS world. Geometry can retain the source float rounding.
    bool m_reportResiduals = false;
    bool m_nativeFloatArithmetic;
    btAlignedObjectArray<btPhysXTgs1DRow> m_rows;
    btPhysXTgsJointRows()
        : m_owner(0), m_anchorA(0, 0, 0), m_anchorB(0, 0, 0),
          m_body0WorldOffset(0,0,0), m_breakForce(SIMD_INFINITY), m_breakTorque(SIMD_INFINITY),
          m_linearMassScaleA(1), m_linearMassScaleB(1),
          m_angularMassScaleA(1), m_angularMassScaleB(1), m_nativeFloatArithmetic(false) {}
};

#endif
