// Optional substep boundary. Keep external callbacks out of ordinary calls.
// Restore dynamic rigid body kinematics on hook rejection. This guard does
// not undo caller callbacks, contact manifolds or earlier successful substeps.
namespace btHook {
struct RigidCheckpoint {
    btRigidBody* b;
    btTransform pose,interpolation;
    btQuaternion rotation;
    btVector3 v,w,iv,iw;
    int flags,activation;
    btScalar time;
    explicit RigidCheckpoint(btRigidBody* p)
        :b(p),pose(p->getCenterOfMassTransform()),interpolation(p->getInterpolationWorldTransform()),
         rotation(p->getCenterOfMassRotation()),v(p->getLinearVelocity()),w(p->getAngularVelocity()),
         iv(p->getInterpolationLinearVelocity()),iw(p->getInterpolationAngularVelocity()),
         flags(p->getFlags()),activation(p->getActivationState()),time(p->getDeactivationTime()){}
    void restore()const {
        b->setCompanionId(-1);
        b->setFlags(flags);
        if(!b->isStaticOrKinematicObject()){
            if(btMatrix3x3(rotation)==pose.getBasis())b->setCenterOfMassPose(pose.getOrigin(),rotation);
            else b->setCenterOfMassTransform(pose);
            b->setLinearVelocity(v);b->setAngularVelocity(w);
            b->setInterpolationWorldTransform(interpolation);
            b->setInterpolationLinearVelocity(iv);b->setInterpolationAngularVelocity(iw);
            b->forceActivationState(activation);b->setDeactivationTime(time);
        }
    }
};
struct WorldScope {
    Run& r;
    std::vector<RigidCheckpoint> checkpoints;
    WorldScope(Run& run,btPhysXTgsDynamicsWorld& w):r(run){
        checkpoints.reserve(w.getNumCollisionObjects());
        for(int i=0;i<w.getNumCollisionObjects();++i)
            if(btRigidBody* body=btRigidBody::upcast(w.getCollisionObjectArray()[i]))checkpoints.emplace_back(body);
        r.owners.clear();r.names.clear();r.keys.clear();
        r.siPhase=BT_HOOK_SINGLE;r.mixed=false;r.solver=w.getConstraintSolver();
        ++r.substep;r.inside=true;
    }
    void reject(){for(const auto& s:checkpoints)s.restore();}
    ~WorldScope(){r.si.clear();r.solver=nullptr;r.inside=false;}
};
}
