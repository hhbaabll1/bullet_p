// An application may opt into substep recovery. The provider ABI and
// its caches stay separate from the physical records in this image.
using Access=d6::LifecycleAccess;
using Wire=d6::detail::Wire;
using Bytes=btAlignedObjectArray<unsigned char>;
struct MotorState {
    d6::detail::SavedJoint joint;
    int sweeps=0;
    // One physical substep can overwrite at most one physical sample.
    // Disk snapshots retain the entire chronological ring.
    size_t used=0,head=0;
    d6::ImpulseSample overwritten{};
    Access::State* owner=nullptr;
    bool source=false,paired=false,stored=false;
    uint32_t cacheFlags=0;
    D6Pose signedPose[2]{d6::identityPose(),d6::identityPose()};
    uint64_t substep=0;
    // Config and immutable endpoints must agree before any mutation.
    void layout(Wire& w){
        auto& j=joint;
        w.io(j.id);w.io(j.slot);w.io(j.p);d6::detail::backendIO(w,j.route);
        for(int i=0;i<2;++i){w.io(j.actor[i]);w.io(j.offset[i]);}
        uint32_t budget=uint32_t(sweeps+1);
        w.io(budget);w.io(source);w.io(stored);w.io(cacheFlags);
    }
    void io(Wire& w,size_t& budget){
        joint.io(w,budget);
        w.io(substep);w.io(paired);
        if(paired){
            if(!source || !joint.p.desc.extended_limits)w.fail();
            for(auto& p:signedPose){w.io(p);if(!d6::detail::valid(p))w.fail();}
        }
        if(!joint.typed || substep==UINT64_MAX)w.fail();
    }
};
struct PeerState {
    btTypedConstraint* identity=nullptr;
    uint32_t kind=0,route=0;
    uint64_t endpoints[2]{};
    bool enabled=false,suppressed=false,broken=false,feedback=false;
    btScalar impulse=0,ratio=0;
    btJointFeedback reaction{};
    btPhysXTgsFeedback wrench;
    Bytes phase;
    bool coupled=false;
    void io(Wire& w){
        w.io(enabled);w.io(suppressed);w.io(broken);w.io(impulse);
        for(auto* v:{&wrench.m_forceA,&wrench.m_forceB,&wrench.m_torqueA,&wrench.m_torqueB,
                     &wrench.m_linearImpulse,&wrench.m_angularImpulse})w.io(*v);
        w.io(wrench.m_broken);
        if(feedback){
            w.io(reaction.m_appliedForceBodyA);w.io(reaction.m_appliedForceBodyB);
            w.io(reaction.m_appliedTorqueBodyA);w.io(reaction.m_appliedTorqueBodyB);
        }
        if(coupled){
            Bytes active;active.copyFromArray(phase);
            w.blob(phase);
            // BTPXCP01 encodes category, both stable IDs and reference signs.
            if(active.size()<36 || phase.size()!=active.size() ||
               std::memcmp(&active[0],&phase[0],35)!=0 || phase[35]>3 ||
               bool(phase[35]&2)!=broken)w.fail();
        }
    }
    void layout(Wire& w) {
        w.io(kind);w.io(route);w.io(endpoints[0]);w.io(endpoints[1]);
        w.io(feedback);w.io(coupled);w.io(ratio);
    }
};
bool hasRef(btRigidBody& b,btTypedConstraint* q){
    for(int j=0;j<b.getNumConstraintRefs();++j)if(b.getConstraintRef(j)==q)return true;
    return false;
}
struct Image {
    btScalar carry=0,fixed=0;
    std::vector<btRigidBody*> bodies;
    std::vector<btTransform> graphics;
    std::vector<d6::detail::ActorState> actors;
    std::vector<PeerState> peers;
    std::vector<MotorState> motors;
    static uint64_t index(const btRigidBody& b){
        return &b==&btTypedConstraint::getFixedBody()?0:uint64_t(b.getWorldArrayIndex()+1);
    }
    bool oneStep=false;
    D6Status capture(Context& c,bool stepOnly=false){
        oneStep=stepOnly;
        World& w=c.world;
        Access::clock(w,carry,fixed,false);
        const int n=w.getNumCollisionObjects();
        if(!n || n>65536 || c.joints.empty() || c.joints.size()>65536)return D6_UNSUPPORTED;
        actors.resize(n);bodies.resize(n);graphics.resize(n,btTransform::getIdentity());
        for(int i=0;i<n;++i){
            auto* b=btRigidBody::upcast(w.getCollisionObjectArray()[i]);
            actors[i].id=i+1;bodies[i]=b;actors[i].motionDriven=true;
            if(b && b->getMotionState())b->getMotionState()->getWorldTransform(graphics[i]);
            if(!b || index(*b)!=uint64_t(i+1) || !actors[i].capture(w,*b))return D6_UNSUPPORTED;
        }
        peers.resize(w.getNumConstraints());
        std::map<btTypedConstraint*,unsigned> slots;
        for(int i=0;i<w.getNumConstraints();++i){
            auto* q=w.getConstraint(i);
            auto& p=peers[i];p.identity=q;slots.emplace(q,i);
            p.kind=uint32_t(q->getConstraintType());p.route=uint32_t(w.getConstraintBackend(q));
            p.endpoints[0]=index(q->getRigidBodyA());p.endpoints[1]=index(q->getRigidBodyB());
            p.enabled=q->isEnabled();p.broken=q->isPhysXBroken();
            p.suppressed=hasRef(q->getRigidBodyA(),q);
            p.impulse=q->internalGetAppliedImpulse();p.wrench=q->getPhysXTgsFeedback();
            if(auto* f=q->getJointFeedback()){p.feedback=true;p.reaction=*f;}
            if(auto* link=dynamic_cast<btPhysXCouplingConstraint*>(q)){
                p.ratio=link->getRatio();
                if(link->getReference(0) || link->getReference(1)){
                    if(!link->saveCouplingPhase(p.phase).isOk())return D6_UNSUPPORTED;
                    p.coupled=true;
                }
            }
        }
        motors.reserve(c.joints.size());
        size_t budget=262144;
        for(auto& e:c.joints){
            if(!e.second.joint.alive())return D6X_STALE;
            auto& s=Access::state(e.second.joint);
            if(!s.typed || !slots.count(s.owner()) || !s.attached())return D6_UNSUPPORTED;
            if(!oneStep){
                if(s.limit>budget)return D6_CAPACITY;
                budget-=s.limit;
            }
            motors.emplace_back();auto& m=motors.back();auto& j=m.joint;
            j.id=s.diag.id;j.slot=slots.at(s.owner());j.typed=true;j.route=s.backend();j.p=s.config;
            j.enabled=s.owner()->isEnabled();j.broken=s.owner()->isBroken();
            j.force=s.owner()->getCommonParameters().m_breakForce;
            j.torque=s.owner()->getCommonParameters().m_breakTorque;
            j.hasCover=s.hasCover;if(j.hasCover)j.cover=s.cover;
            j.revision=s.diag.revision;j.completed=s.diag.completed;j.calls=s.diag.prepareCalls;
            j.capacity=s.limit;m.owner=&s;
            if(oneStep){
                m.used=s.samples.size();m.head=s.head;
                if(m.used && m.used==s.limit)m.overwritten=s.samples[s.head];
            }else s.ordered(j.history);
            m.source=s.sourceSetter;m.sweeps=s.sweeps;m.stored=s.rowStored;m.paired=s.pairValid;
            if(s.common){m.cacheFlags=s.common->options.flags;m.substep=s.common->substep;}
            for(int i=0;i<2;++i){
                j.actor[i]=s.ends[i].body?index(*s.ends[i].body):0;
                j.offset[i]=s.ends[i].actorInCom;
                if(m.paired)m.signedPose[i].q=s.pair[i];
            }
        }
        std::sort(motors.begin(),motors.end(),[](const MotorState& a,const MotorState& b){
            return a.joint.slot<b.joint.slot;
        });
        return D6_OK;
    }
    // The envelope uses the existing bounded CRC wire codec. It carries
    // an independent payload tag and never stores handles or pointers.
    bool io(Wire& w,bool load){
        uint32_t magic=D6L_EXT_HOST,version=D6L_ABI_V2,nb=actors.size(),nc=peers.size(),nj=motors.size();
        w.io(magic);w.io(version);w.io(nb);w.io(nc);w.io(nj);
        if(!w.good() || magic!=D6L_EXT_HOST || version!=D6L_ABI_V2 ||
           nb!=actors.size() || nc!=peers.size() || nj!=motors.size())return false;
        w.io(carry);w.io(fixed);
        if(carry<0 || fixed<0 || (fixed>0 && carry>fixed))return false;
        for(size_t i=0;i<actors.size();++i){
            actors[i].io(w);
            bool present=bodies[i]->getMotionState()!=nullptr;w.io(present);
            if(present!=(bodies[i]->getMotionState()!=nullptr))return false;
            if(present)d6::detail::frameIO(w,graphics[i]);
            if(!w.good() || actors[i].id!=i+1)return false;
        }
        size_t budget=262144;
        for(auto& m:motors){
            Wire expected;m.layout(expected);
            uint32_t sweeps=uint32_t(m.sweeps+1);
            w.io(sweeps);w.io(m.source);w.io(m.stored);w.io(m.cacheFlags);
            if(sweeps!=uint32_t(m.sweeps+1))return false;
            m.io(w,budget);
            Wire got;m.layout(got);
            if(!w.good() || !got.good() || !expected.good() || got.encoded()!=expected.encoded())return false;
        }
        for(auto& p:peers){
            Wire expected;p.layout(expected);
            p.layout(w);
            Wire got;p.layout(got);
            if(!w.good() || !got.good() || !expected.good() || got.encoded()!=expected.encoded())return false;
            p.io(w);if(!w.good())return false;
        }
        for(auto& m:motors){
            const auto& p=peers[m.joint.slot];
            if(p.enabled!=m.joint.enabled || p.broken!=m.joint.broken)return false;
        }
        return !load || w.done();
    }
    bool matches(Context& c){
        auto& world=c.world;
        if(c.joints.size()!=motors.size() || int(actors.size())!=world.getNumCollisionObjects() ||
           int(peers.size())!=world.getNumConstraints())return false;
        for(int i=0;i<world.getNumCollisionObjects();++i)
            if(world.getCollisionObjectArray()[i]!=bodies[i] || !actors[i].matches(world,*bodies[i]))return false;
        for(int i=0;i<world.getNumConstraints();++i){
            auto* q=world.getConstraint(i);
            if(peers[i].identity!=q || bool(q->getJointFeedback())!=peers[i].feedback)return false;
        }
        return true;
    }
    bool apply(Context& c){
        auto& w=c.world;
        if(!matches(c))return false;
        // Finish every potentially allocating operation before overwriting
        // joint histories. A disk import has its own independent undo image.
        if(!oneStep)for(auto& m:motors)m.joint.history.reserve(m.joint.capacity);
        for(auto& p:peers)if(p.coupled){
            auto* q=static_cast<btPhysXCouplingConstraint*>(p.identity);
            if(!q->restoreCouplingPhase(p.phase).isOk() || q->getRatio()!=p.ratio)return false;
        }
        for(auto& m:motors){
            auto& s=*m.owner;auto& j=m.joint;
            if(s.diag.id!=j.id || s.owner()!=peers[j.slot].identity)return false;
            auto params=s.owner()->getCommonParameters();
            if(params.m_breakForce!=j.force || params.m_breakTorque!=j.torque){
                params.m_breakForce=j.force;params.m_breakTorque=j.torque;
                if(!s.owner()->setCommonParameters(params).isOk())return false;
            }
            s.invalidate();s.phase.reset();s.framesValid=s.rawValid=s.latched=s.masked=false;
            s.diag.revision=j.revision;s.diag.completed=j.completed;s.diag.prepareCalls=j.calls;
            s.diag.hasLastBatch=false;s.diag.lastStatus=D6_OK;
            s.hasCover=j.hasCover;s.cover=j.cover;s.pairValid=m.paired;
            for(int i=0;i<2;++i)s.pair[i]=m.signedPose[i].q;
            if(oneStep){
                s.samples.resize(m.used);s.head=m.head;
                if(m.used && m.used==j.capacity)s.samples[m.head]=m.overwritten;
            }else{
                s.samples.swap(j.history);s.head=0;s.limit=j.capacity;
            }
            if(s.common){
                s.common->substep=m.substep;s.common->tgsLayout.reset();s.common->nativePeers.clear();
                s.common->reason=D6_REUSE_NO_HISTORY;
            }
            s.repairRefs=j.broken && !peers[j.slot].suppressed;
        }
        for(auto& p:peers){
            auto* q=p.identity;
            if(auto* joint=dynamic_cast<btPhysXOrdinaryRigidJoint*>(q)){
                if(joint->isBroken() && !p.broken)joint->repair();
                if(p.broken && !joint->isBroken()){
                    btPhysXTgsFeedback broken;broken.m_broken=true;
                    joint->onPhysXTgsFeedback(broken);
                }
            }
            q->onPhysXTgsFeedback(p.wrench);q->internalSetAppliedImpulse(p.impulse);
            if(p.feedback)*q->getJointFeedback()=p.reaction;
            q->setEnabled(p.enabled);
            if(p.suppressed!=hasRef(q->getRigidBodyA(),q))
                for(auto* b:{&q->getRigidBodyA(),&q->getRigidBodyB()}){
                    if(p.suppressed)b->addConstraintRef(q);else b->removeConstraintRef(q);
                }
        }
        // Coupling restore and repair can wake endpoints. Restore the
        // scene clock and actors last, including sleep, interpolation and loads.
        Access::clock(w,carry,fixed,true);
        auto& route=w.getContactRouting();
        if(route.isSceneContactGenerationEnabled())
            for(auto* b:bodies)if(!route.resetSceneContactCache(*b).isOk())return false;
        // Never warm start from a rejected contact, even if Bullet keeps
        // a persistent pair for the next call. Keep application point data.
        auto* dispatcher=w.getDispatcher();
        for(int i=0;i<dispatcher->getNumManifolds();++i){
            auto* m=dispatcher->getManifoldByIndexInternal(i);
            route.invalidatePairPatches(*m->getBody0(),*m->getBody1());
            for(int k=0;k<m->getNumContacts();++k){
                auto& pt=m->getContactPoint(k);
                pt.m_appliedImpulse=pt.m_appliedImpulseLateral1=pt.m_appliedImpulseLateral2=0;
            }
        }
        for(size_t i=0;i<actors.size();++i){
            if(!actors[i].apply(w,*bodies[i]))return false;
            bodies[i]->setCompanionId(-1);
            if(auto* target=bodies[i]->getMotionState())target->setWorldTransform(graphics[i]);
        }
        return true;
    }
    bool resume(Context& c) noexcept {
        try{return apply(c);}catch(...){return false;}
    }
};

D6Status storeState(H w,const char* path,bool load){
    if(!path || !*path)return D6_INVALID;
    return visit(w,[&](Context& c)->D6Status {
        Wire wire;
        if(load && !wire.load(path))return D6_INVALID;
        Image candidate;
        if(auto rc=candidate.capture(c))return rc;
        if(!candidate.io(wire,load))return D6_INVALID;
        if(!load)return wire.save(path)?D6_OK:D6_OPEN_FAILED;
        if(!candidate.matches(c))return D6_INVALID;
        Image undo;
        if(auto rc=undo.capture(c))return rc;
        if(candidate.resume(c))return D6_OK;
        if(!undo.resume(c)){++c.life.failed;return D6_INTERNAL;}
        return D6_INVALID;
    });
}
D6Status failure(Context& c){
    if(auto rc=c.world.lastStatus())return rc;
    return d6::D6_HOST_REJECTED;
}
D6Status runOne(Context& c,btScalar dt){
    if(c.life.active && !btCacheHooksActive(&c.world)){
        struct Idle final:btSolverHooks {
            btSolverRowKey identify(const btTypedConstraint&,int)override{return {};}
            bool batch(const btSolverEvent&,const btSolverBatch&)override{return true;}
        } hook;
        return btStepWithSolverHooks(c.world,hook,dt,1,dt)==1?D6_OK:failure(c);
    }
    return c.world.stepSimulation(dt,1,dt)==1?D6_OK:failure(c);
}
template<class F>D6Status protectedStep(Context& c,F run){
    if(!c.life.active)return run();
    Image image;
    if(auto rc=image.capture(c,true))return rc;
    struct Guard {
        const btPhysXTgsDynamicsWorld* parent=btTwo::protectedWorld;
        Guard(World& w){btTwo::protectedWorld=&w;}
        ~Guard(){btTwo::protectedWorld=parent;}
    } guard(c.world);
    D6Status rc=D6_INTERNAL;
    try{rc=run();}catch(...){rc=D6_INTERNAL;}
    if(rc==D6_OK){++c.life.committed;return D6_OK;}
    if(!image.resume(c)){++c.life.failed;return D6_INTERNAL;}
    ++c.life.rolled_back;
    return rc;
}
