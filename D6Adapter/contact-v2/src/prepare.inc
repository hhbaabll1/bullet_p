// The real islands are available only after collision detection. Kinematic
// and static anchors can be shared without joining the dynamic components.
void checkContactGroups(btPhysXTgsDynamicsWorld& world, btTwo::Session& plan,
                        const btContactSolverInfo& info){
    auto* dispatcher=world.getDispatcher();
    std::unordered_set<int> shared;
    plan.contactPairs.clear();
    for(int i=0;i<world.getNumConstraints();++i){
        auto* c=world.getConstraint(i);
        if(!c->isEnabled() || c->isPhysXBroken() || !plan.owners.count(c))continue;
        for(auto* b:{&c->getRigidBodyA(),&c->getRigidBodyB()})
            if(!b->isStaticOrKinematicObject() && b->getIslandTag()>=0)
                shared.insert(b->getIslandTag());
    }
    auto relevant=[&](const btCollisionObject* b){
        return !b->isStaticOrKinematicObject() && shared.count(b->getIslandTag());
    };
    for(int i=0;i<world.getNumConstraints();++i){
        auto* c=world.getConstraint(i);
        if(!c->isEnabled() || c->isPhysXBroken() ||
           (!relevant(&c->getRigidBodyA()) && !relevant(&c->getRigidBodyB())))continue;
        if(c->getOverrideNumSolverIterations()>0)
            btHook::fail("per-joint budget in paired island");
    }
    for(int i=0;i<dispatcher->getNumManifolds();++i){
        auto* m=dispatcher->getManifoldByIndexInternal(i);
        const auto* a=m->getBody0();const auto* b=m->getBody1();
        if(!relevant(a) && !relevant(b))continue;
        if(!a->hasContactResponse() || !b->hasContactResponse() || !dispatcher->needsResponse(a,b))continue;
        bool active=false;
        for(int j=0;j<m->getNumContacts();++j){
            auto d=m->getContactPoint(j).getDistance();
            if(!std::isfinite(d) || d<=m->getContactProcessingThreshold())active=true;
        }
        if(!active)continue;
        if(!plan.contacts || plan.warm || info.m_globalCfm!=0 || info.m_frictionCFM!=0)
            btHook::fail("cold rigid contact permission required");
        try{validateContact(plan,m,info);}
        catch(const std::runtime_error&){btHook::fail("incompatible rigid contact or missing permission");}
        plan.contactPairs.insert(m);
    }
}
