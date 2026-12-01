/* Bullet extension, 2026. Distributed under the Bullet zlib license. */
#ifndef BT_PHYSX_TGS_DYNAMICS_WORLD_H
#define BT_PHYSX_TGS_DYNAMICS_WORLD_H

#include "btDiscreteDynamicsWorld.h"
#include "BulletDynamics/ConstraintSolver/btConstraintExtension.h"

// A world-wide default can be overridden for each constraint. Contacts always
// use Bullet's contact solver; TGS applies only to joints with a row adapter.
enum btConstraintSolverBackend
{
    BT_CONSTRAINT_BACKEND_BULLET = 0,
    BT_CONSTRAINT_BACKEND_PHYSX_TGS = 1
};

class btPhysXTgsDynamicsWorld : public btDiscreteDynamicsWorld
{
    struct BackendChoice
    {
        btTypedConstraint* constraint;
        btConstraintSolverBackend backend;
        BackendChoice(btTypedConstraint* c, btConstraintSolverBackend b)
            : constraint(c), backend(b) {}
    };
    btAlignedObjectArray<BackendChoice> m_backendChoices;
    btConstraintSolverBackend m_defaultBackend;
    int m_positionIterations, m_velocityIterations, m_preparedRowCount;
    int m_bulletJointRowCount, m_bulletContactRowCount, m_interleavedIterationCount;
    btScalar m_lengthScale, m_biasCoefficient;
    btScalar m_maxLinearVelocity, m_maxAngularVelocity;
    bool m_customBiasCoefficient;
    btConstraintStatus m_tgsStatus;
protected:
    virtual void internalSingleStepSimulation(btScalar timeStep);
public:
    btPhysXTgsDynamicsWorld(btDispatcher*, btBroadphaseInterface*, btCollisionConfiguration*);
    void setDefaultConstraintBackend(btConstraintSolverBackend backend);
    btConstraintStatus setConstraintBackend(btTypedConstraint* constraint,
        btConstraintSolverBackend backend);
    btConstraintSolverBackend getConstraintBackend(const btTypedConstraint* constraint) const;
    virtual void removeConstraint(btTypedConstraint* constraint);
    void setTgsIterations(int positionIterations, int velocityIterations);
    void setTgsLengthScale(btScalar lengthScale);
    btConstraintStatus setTgsVelocityLimits(btScalar linear,btScalar angular);
    void setTgsBiasCoefficient(btScalar coefficient);
    int getTgsPreparedRowCount() const { return m_preparedRowCount; }
    int getBulletPreparedJointRowCount() const { return m_bulletJointRowCount; }
    int getBulletPreparedContactRowCount() const { return m_bulletContactRowCount; }
    int getInterleavedIterationCount() const { return m_interleavedIterationCount; }
    const btConstraintStatus& getTgsStatus() const { return m_tgsStatus; }
    virtual int stepSimulation(btScalar timeStep, int maxSubSteps = 1,
        btScalar fixedTimeStep = btScalar(1.) / btScalar(60.));
};

#endif
