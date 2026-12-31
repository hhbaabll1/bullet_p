#if D6_HOST_BYTES == 8
// Integrate at the existing virtual boundary between position and final velocity.
// All phase snapshots, angular motion, external loads and unconstrained axes stay
// in btScalar. No second world step or post-callback correction is performed.
void World::integrateTransforms(btScalar dt) {
    auto* session=btTwo::get(this);
    if(!session || session->spatial!=D6Z_RHS32){
        d6::World::integrateTransforms(dt);
        return;
    }
    auto& p=d6rhs::plan(*session);
    if(p.native){
        for(int i=0;i<getNumConstraints();++i){
            auto* joint=getConstraint(i);
            if(!joint->isEnabled() || joint->isPhysXBroken() || p.owners.count(joint))continue;
            p.exclude(&joint->getRigidBodyA());
            p.exclude(&joint->getRigidBodyB());
        }
    }
    btAlignedObjectArray<btRigidBody*> host;
    btAlignedObjectArray<btRigidBody*> selected;
    btAlignedObjectArray<btTransform> staged;
    for(int i=0;i<m_nonStaticRigidBodies.size();++i){
        auto* b=m_nonStaticRigidBodies[i];
        const auto mask=p.mask(b);
        auto it=p.axes.find(b);
        const bool turn=it!=p.axes.end() && it->second.axial(b->getAngularVelocity());
        if((!mask && !turn) || !b->isActive() || b->isStaticOrKinematicObject() || !p.motion.count(b)){
            host.push_back(b);
            continue;
        }
        if(b->getCcdMotionThreshold()!=0)throw std::domain_error("CCD is host-owned");
        btTransform next;
        b->predictIntegratedTransform(dt,next);
        for(int k=0;k<3;++k)if(mask&(1u<<k)){
            next.getOrigin()[k]=d6rhs::predict(b->getCenterOfMassPosition()[k],b->getLinearVelocity()[k],dt);
        }
        if(turn){
            double from[12],vel[6]{},to[12];
            btTwo::copyPose(from,b->getCenterOfMassTransform());
            for(int k=0;k<3;++k){
                from[k]=0; // the angular predictor does not use translation
                vel[k+3]=b->getAngularVelocity()[k];
            }
            if(!btTwo::d6vAdvance32(from,vel,dt,to))throw std::domain_error("invalid angular prediction");
            next.setBasis(btMatrix3x3(to[3],to[4],to[5],to[6],to[7],to[8],to[9],to[10],to[11]));
            it->second.rotated=true;
        }
        selected.push_back(b);
        staged.push_back(next);
    }
    if(!selected.size()){
        d6::World::integrateTransforms(dt);
        return;
    }
    for(int i=0;i<selected.size();++i){
        selected[i]->setHitFraction(1);
        selected[i]->proceedToTransform(staged[i]);
    }
    integrateRigidBodyTransforms(host,dt);
}
#endif
