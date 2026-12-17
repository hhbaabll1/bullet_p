/* Bullet extension, 2026. Distributed under the Bullet zlib license. */
#ifndef BT_PHYSX_TGS_DYNAMICS_WORLD_H
#define BT_PHYSX_TGS_DYNAMICS_WORLD_H

#include "BulletDynamics/Dynamics/btPhysXConstraintLifecycle.h"
#include "btDiscreteDynamicsWorld.h"
#include "btPhysXContactRouting.h"

class btPhysXTgsDynamicsWorld : public btDiscreteDynamicsWorld
{
    friend class btPhysXConstraintLifecycle;
    btPhysXConstraintLifecycle m_lifecycle;
public:
    btPhysXConstraintLifecycle& getConstraintLifecycle() { return m_lifecycle; }
    const btPhysXConstraintLifecycle& getConstraintLifecycle() const { return m_lifecycle; }
private:
    void solveSingleStep(btScalar dt);
public:
    ~btPhysXTgsDynamicsWorld() override { m_lifecycle.shutdown(); }
private:
    struct BackendChoice
    {
        btTypedConstraint* constraint;
        btConstraintSolverBackend backend;
        BackendChoice(btTypedConstraint* c, btConstraintSolverBackend b)
            : constraint(c), backend(b) {}
    };
    btAlignedObjectArray<BackendChoice> m_backendChoices;
    btConstraintSolverBackend m_defaultBackend;
    btPhysXContactRouting m_contactRouting;
    int m_positionIterations, m_velocityIterations, m_preparedRowCount;
    int m_bulletJointRowCount, m_bulletContactRowCount, m_interleavedIterationCount;
    btScalar m_lengthScale, m_biasCoefficient;
    btScalar m_maxLinearVelocity, m_maxAngularVelocity;
    bool m_customBiasCoefficient;
    bool m_nativeFloatArithmetic;
    btConstraintStatus m_tgsStatus;
protected:
    virtual void internalSingleStepSimulation(btScalar timeStep);
public:
    btPhysXTgsDynamicsWorld(btDispatcher*, btBroadphaseInterface*, btCollisionConfiguration*);
    void setDefaultConstraintBackend(btConstraintSolverBackend backend);
    btConstraintStatus setConstraintBackend(btTypedConstraint* constraint,
        btConstraintSolverBackend backend);
    btConstraintSolverBackend getConstraintBackend(const btTypedConstraint* constraint) const;
    void addConstraint(btTypedConstraint* constraint, bool disableCollision = false) override;
    virtual void removeConstraint(btTypedConstraint* constraint);
    void removeCollisionObject(btCollisionObject* object) override;
    void removeRigidBody(btRigidBody* body) override;
    void performDiscreteCollisionDetection() override;
    btPhysXContactRouting& getContactRouting() { return m_contactRouting; }
    const btPhysXContactRouting& getContactRouting() const { return m_contactRouting; }
    void setTgsIterations(int positionIterations, int velocityIterations);
    void setTgsLengthScale(btScalar lengthScale);
    btConstraintStatus setTgsVelocityLimits(btScalar linear,btScalar angular);
    void setTgsBiasCoefficient(btScalar coefficient);
    // Use the pinned CPU 1D solver's float operation order, even in a double build.
    void setTgsNativeFloatArithmetic(bool enabled) { m_nativeFloatArithmetic = enabled; }
    int getTgsPreparedRowCount() const { return m_preparedRowCount; }
    int getBulletPreparedJointRowCount() const { return m_bulletJointRowCount; }
    int getBulletPreparedContactRowCount() const { return m_bulletContactRowCount; }
    int getInterleavedIterationCount() const { return m_interleavedIterationCount; }
    const btConstraintStatus& getTgsStatus() const { return m_tgsStatus; }
    virtual int stepSimulation(btScalar timeStep, int maxSubSteps = 1,
        btScalar fixedTimeStep = btScalar(1.) / btScalar(60.));
};

#endif
