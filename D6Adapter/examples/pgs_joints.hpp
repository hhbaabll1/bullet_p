#pragma once
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btFixedConstraint.h>
#include <stdexcept>

namespace pgs {
enum Case { Point, Hinge, Slider, Fixed, Generic, Contact };
const char* const names[]={"Point2Point","Hinge","Slider","Fixed","Generic6Dof","ContactFriction"};

// All five joints transmit Y motion between initially coincident centers.
inline btTypedConstraint* makeJoint(Case scene,btRigidBody& a,btRigidBody& b) {
    const auto frame=btTransform::getIdentity();
    const btVector3 zero(0,0,0);
    switch (scene) {
        case Point: return new btPoint2PointConstraint(a,b,zero,zero);
        case Hinge: return new btHingeConstraint(a,b,frame,frame); // Z hinge
        case Slider: {
            auto* slider=new btSliderConstraint(a,b,frame,frame,true);
            slider->setLowerLinLimit(1); slider->setUpperLinLimit(-1); // free X
            slider->setLowerAngLimit(1); slider->setUpperAngLimit(-1);
            return slider;
        }
        case Fixed: return new btFixedConstraint(a,b,frame,frame);
        case Generic: {
            auto* joint=new btGeneric6DofConstraint(a,b,frame,frame,true);
            joint->setLinearLowerLimit(btVector3(1,0,1)); // lock only Y
            joint->setLinearUpperLimit(btVector3(-1,0,-1));
            joint->setAngularLowerLimit(btVector3(1,1,1));
            joint->setAngularUpperLimit(btVector3(-1,-1,-1));
            // The legacy 6DoF emits a passive row only outside the limits.
            // At exact alignment use its native zero-speed motor to hold Y.
            auto* motor=joint->getTranslationalLimitMotor();
            motor->m_enableMotor[1]=true;
            motor->m_targetVelocity[1]=0;
            motor->m_maxMotorForce[1]=1024;
            return joint;
        }
        case Contact: return nullptr; // Bullet generates the contact and friction rows.
    }
    throw std::runtime_error("unknown scene");
}

}
