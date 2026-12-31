            // Active native islands unrelated to an external joint keep their
            // original SI behavior. Validate shared contacts before any island
            // writes back, including state changed by a pre-tick callback.
            if(paired->native){
                std::unordered_set<int> islands;
                for(int i=0;i<getNumConstraints();++i){
                    auto* c=getConstraint(i);
                    if(!paired->owners.count(c) || !c->isEnabled())continue;
                    for(auto* b:{&c->getRigidBodyA(),&c->getRigidBodyB()})
                        if(b->getIslandTag()>=0)islands.insert(b->getIslandTag());
                }
                const auto& info=getSolverInfo();
                auto valid=[](const btVector3& v){
                    return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
                };
                for(int i=0;i<getDispatcher()->getNumManifolds();++i){
                    const auto& m=*getDispatcher()->getManifoldByIndexInternal(i);
                    const auto* a=m.getBody0();const auto* b=m.getBody1();
                    if(!islands.count(a->getIslandTag()) && !islands.count(b->getIslandTag()))continue;
                    if(!a->hasContactResponse() || !b->hasContactResponse())continue;
                    bool live=false;
                    for(int j=0;j<m.getNumContacts();++j)
                        if(m.getContactPoint(j).getDistance()<=m.getContactProcessingThreshold())live=true;
                    if(!live)continue;
                    if(!paired->contacts || paired->warm || info.m_globalCfm!=0 || info.m_frictionCFM!=0 ||
                       !(info.m_erp2>=0 && info.m_erp2<=1) ||
                       !(info.m_sor>0 && std::isfinite(info.m_sor)) ||
                       !(info.m_linearSlop>=0 && std::isfinite(info.m_linearSlop)) ||
                       !(info.m_restitutionVelocityThreshold>=0 && std::isfinite(info.m_restitutionVelocityThreshold)))
                        btHook::fail("shared contacts require the rigid cold contact policy");
                    for(auto* object:{a,b}){
                        const auto* body=btRigidBody::upcast(object);
                        if(!body || body->isKinematicObject() || body->getCcdMotionThreshold()!=0 ||
                           body->getLinearFactor()!=btVector3(1,1,1) || body->getAngularFactor()!=btVector3(1,1,1) ||
                           body->hasAnisotropicFriction() ||
                           body->hasAnisotropicFriction(btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION))
                            btHook::fail("extended contact policy required");
                    }
                    for(int j=0;j<m.getNumContacts();++j){
                        const auto& cp=m.getContactPoint(j);
                        if(!valid(cp.m_normalWorldOnB) || btFabs(cp.m_normalWorldOnB.length2()-1)>btScalar(1e-3) ||
                           !valid(cp.getPositionWorldOnA()) || !valid(cp.getPositionWorldOnB()) ||
                           (cp.m_contactPointFlags & ~BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED) ||
                           ((cp.m_contactPointFlags & BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED) &&
                             (!valid(cp.m_lateralFrictionDir1) || !valid(cp.m_lateralFrictionDir2))) ||
                           cp.m_contactMotion1!=0 || cp.m_contactMotion2!=0 || cp.m_frictionCFM!=0 ||
                           cp.m_combinedRollingFriction!=0 || cp.m_combinedSpinningFriction!=0 ||
                           !std::isfinite(cp.getDistance()) || !std::isfinite(cp.m_combinedFriction) ||
                           cp.m_combinedFriction<0 || !(cp.m_combinedRestitution>=0 && cp.m_combinedRestitution<=1))
                            btHook::fail("unsupported material or contact point");
                    }
                }
            }
