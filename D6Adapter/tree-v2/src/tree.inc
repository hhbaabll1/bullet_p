// The same native V1 custom constraint feeds both host routes. Tree handles
// are never accepted as ordinary body handles by the rigid session tables.
struct TreeWorld::Impl {
    using S=d6::LifecycleAccess::State;
    Lease lease;
    d6::Session session;
    const std::thread::id thread=std::this_thread::get_id();
    bool inside=false;
    TreeStats counters;
    std::map<H,d6::Joint> joints;
    std::vector<const btTypedConstraint*> skipped;
    static S& state(d6::Joint& j){return d6::LifecycleAccess::state(j);}
    struct Motor {
        H key;
        S* identity;
        d6::JointInfo diag;
        d6::Backend backend;
        bool enabled,broken,hasCover,repairRefs,suppressed;
        btQuaternion cover;
        D6InputV1 input;
        D6BatchV1 batch;
        btPhysXTgsFeedback feedback;
        btScalar applied,force,torque;
        unsigned limit;
        size_t size,head;
        std::vector<d6::ImpulseSample> ring;
        Motor(H id,S& s,bool single):key(id),identity(&s),diag(s.diag),backend(s.backend()),
            enabled(s.owner()->isEnabled()),broken(s.owner()->isBroken()),hasCover(s.hasCover),
            repairRefs(s.repairRefs),suppressed(hasRef(s.owner()->getRigidBodyA(),s.owner())),
            cover(s.cover),input(s.latest),batch(s.batch),feedback(s.owner()->getPhysXTgsFeedback()),
            applied(s.owner()->internalGetAppliedImpulse()),force(s.owner()->getCommonParameters().m_breakForce),
            torque(s.owner()->getCommonParameters().m_breakTorque),
            limit(s.limit),size(s.samples.size()),head(s.head){
            if(!single)ring=s.samples;
            else if(size && size==limit)ring.push_back(s.samples[head]);
        }
        bool matches(Impl& c) const {
            auto it=c.joints.find(key);
            if(it==c.joints.end() || !it->second.alive())return false;
            auto& s=state(it->second);
            return identity==&s && s.attached() && s.backend()==backend && s.limit==limit &&
                s.diag.revision==diag.revision && s.owner()->getCommonParameters().m_breakForce==force &&
                s.owner()->getCommonParameters().m_breakTorque==torque;
        }
        void apply(bool single) const {
            auto& s=*identity;auto* q=s.owner();
            if(q->isBroken() && !broken)q->repair();
            if(!q->isBroken() && broken){
                btPhysXTgsFeedback f;f.m_broken=true;q->onPhysXTgsFeedback(f);
            }
            q->onPhysXTgsFeedback(feedback);q->internalSetAppliedImpulse(applied);
            q->setEnabled(enabled);
            if(hasRef(q->getRigidBodyA(),q)!=suppressed)
                for(auto* b:{&q->getRigidBodyA(),&q->getRigidBodyB()}){
                    if(suppressed)b->addConstraintRef(q);else b->removeConstraintRef(q);
                }
            s.repairRefs=repairRefs;s.latched=s.masked=s.rawValid=s.framesValid=false;
            s.hasCover=hasCover;s.cover=cover;s.diag=diag;
            s.latest=input;s.batch=batch;s.head=head;
            if(single){s.samples.resize(size);if(!ring.empty())s.samples[head]=ring.front();}
            else s.samples=ring;
        }
    };
    struct Snapshot {
        std::shared_ptr<D6TreeSnapshot> trees;
        std::vector<Motor> motors;
        struct Body {int index;btRigidBody* identity;d6::detail::ActorState actor;};
        std::vector<Body> bodies;
        btScalar carry=0,fixed=0;
        bool single=false;
        int count=0;
        D6Status capture(TreeWorld& w,Impl& c,bool one){
            single=one;
            // Native peers, contacts, scripts and kinematic targets have
            // independent state and are outside this transaction domain.
            if(c.joints.empty() || int(c.joints.size())!=w.getNumConstraints()+w.getNumTgsConstraints())
                return D6_UNSUPPORTED;
            trees=D6TreeSnapshot::capture(w);
            if(!trees)return D6_UNSUPPORTED;
            count=w.getNumCollisionObjects();carry=w.m_localTime;fixed=w.m_fixedTimeStep;
            for(int i=0;i<count;++i){
                auto* object=w.getCollisionObjectArray()[i];
                auto* b=btRigidBody::upcast(object);
                if(!b){
                    if(object->getInternalType()!=btCollisionObject::CO_FEATHERSTONE_LINK)return D6_UNSUPPORTED;
                    continue;
                }
                if(b->getMotionState() || b->isKinematicObject() || !b->getBroadphaseHandle() ||
                   b->getBroadphaseHandle()->m_collisionFilterMask!=0)return D6_UNSUPPORTED;
                bodies.emplace_back();
                auto& dst=bodies.back();dst.index=i;dst.identity=b;dst.actor.id=i+1;
                if(!dst.actor.capture(w,*b))return D6_UNSUPPORTED;
            }
            motors.reserve(c.joints.size());size_t budget=262144;
            for(auto& kv:c.joints){
                if(!kv.second.alive())return D6X_STALE;
                auto& s=state(kv.second);
                if(!one){if(s.limit>budget)return D6_CAPACITY;budget-=s.limit;}
                motors.emplace_back(kv.first,s,one);
            }
            return D6_OK;
        }
        bool matches(TreeWorld& w,Impl& c) const {
            if(!trees || count!=w.getNumCollisionObjects() || motors.size()!=c.joints.size() ||
               int(motors.size())!=w.getNumConstraints()+w.getNumTgsConstraints() || !trees->matches(w))return false;
            for(auto& m:motors)if(!m.matches(c))return false;
            for(auto& b:bodies)if(w.getCollisionObjectArray()[b.index]!=b.identity ||
                !b.actor.matches(w,*b.identity) || b.identity->getMotionState() ||
                b.identity->getBroadphaseHandle()->m_collisionFilterMask!=0)return false;
            return true;
        }
        bool apply(TreeWorld& w,Impl& c) const {
            if(!matches(w,c))return false;
            for(auto& m:motors)m.apply(single);
            for(auto& b:bodies)if(!b.actor.apply(w,*b.identity))return false;
            trees->apply(w);w.m_localTime=carry;w.m_fixedTimeStep=fixed;
            return true;
        }
    };
    std::unique_ptr<Snapshot> saved;
    void collect(){
        for(auto it=joints.begin();it!=joints.end();)
            if(!it->second.alive())it=joints.erase(it);else ++it;
    }
    D6Status run(TreeWorld& w,btScalar dt){
        skipped.reserve(w.getNumTgsConstraints());
        for(auto& e:joints)state(e.second).checkpoint(dt);
        D6Status rc=d6::D6_HOST_REJECTED;
        try {
            const int n=w.btPhysXArticulationDynamicsWorld::stepSimulation(dt,1,dt);
            if(n==1 && w.getArticulationStatus().isOk() && w.getContactRouting().getStatus().isOk() &&
               w.getConstraintLifecycle().getStatus().isOk())rc=D6_OK;
        } catch(...){rc=D6_INTERNAL;}
        for(auto& e:joints){
            if(!e.second.alive())rc=D6X_STALE;
            else if(auto bad=state(e.second).diag.lastStatus)rc=bad;
        }
        auto less=std::less<const btTypedConstraint*>();
        D6TreeSnapshot::skipped(w,skipped);
        std::sort(skipped.begin(),skipped.end(),less);
        for(auto& e:joints)if(e.second.alive()){
            auto& s=state(e.second);
            // The lifecycle can ask for a preview on a sleeping link before
            // the extended solver skips it. Do not publish that as a solve.
            if(!rc && s.linked() && s.diag.hasLastBatch && std::binary_search(skipped.begin(),skipped.end(),s.owner(),less)){
                s.diag.hasLastBatch=false;s.cover=s.savedCover;s.hasCover=s.savedCoverValid;
            }
            s.finish(rc==D6_OK,dt);
        }
        return rc;
    }
};
TreeWorld::~TreeWorld(){ctx_.reset();}
uint32_t TreeWorld::version() noexcept {return D6A_ABI_V2;}
D6Status TreeWorld::bind(H session) noexcept {
    try{
        if(ctx_ || getConstraintLifecycle().busy())return D6_BUSY;
        auto c=std::make_shared<Impl>();
        if(auto rc=impl::pin(session,c->session))return rc;
        c->lease.session=session;
        // Keep provider ownership and raw D6 construction. Rigid-only row
        // preprocessing has no access to the coupled tree inverse response.
        d6::ProviderAccess::raw(c->session);
        ctx_=std::move(c);
        return D6_OK;
    }catch(...){return D6_INTERNAL;}
}
template<class F>D6Status TreeWorld::access(F fn) noexcept {
    if(!ctx_)return D6_NOT_LOADED;
    auto& c=*ctx_;
    if(c.thread!=std::this_thread::get_id() || c.inside || getConstraintLifecycle().busy())return D6_BUSY;
    if(c.counters.poisoned)return D6_INTERNAL;
    struct Exit {bool& in;~Exit(){in=false;}} guard{c.inside};
    c.inside=true;
    try{return fn(c);}catch(...){return D6_INTERNAL;}
}
template<class F>D6Status TreeWorld::use(H id,F fn) noexcept {
    return access([&](Impl& c)->D6Status{
        auto i=c.joints.find(id);
        if(i==c.joints.end() || !i->second.alive())return D6X_STALE;
        return fn(i->second);
    });
}
D6Status TreeWorld::defaults(d6::Parameters& p) noexcept {
    return access([&](Impl& c){return d6::Parameters::defaults(c.session,p);});
}
D6Status TreeWorld::create(uint64_t id,d6::ArticulationEndpoint a,d6::ArticulationEndpoint b,
                           const d6::Parameters& p,d6::Backend backend,H& out) noexcept {
    return access([&](Impl& c)->D6Status {
        c.collect();H key=impl::token();
        if(!key)return D6_CAPACITY;
        auto& j=c.joints[key];
        if(auto rc=j.createArticulation(c.session,*this,id,a,b,p,backend)){c.joints.erase(key);return rc;}
        Impl::state(j).trackedTree=true;out=key;
        return D6_OK;
    });
}
D6Status TreeWorld::destroy(H id) noexcept {
    return access([&](Impl& c)->D6Status{
        auto i=c.joints.find(id);
        if(i==c.joints.end())return D6X_STALE;
        if(!i->second.alive()){c.joints.erase(i);return D6X_STALE;}
        if(auto rc=i->second.destroy())return rc;
        c.joints.erase(i);return D6_OK;
    });
}
D6Status TreeWorld::parameters(H id,d6::Parameters& p) noexcept {
    return use(id,[&](d6::Joint& j){return j.parameters(p);});
}
D6Status TreeWorld::update(H id,const d6::Parameters& p,d6::Backend b) noexcept {
    return use(id,[&](d6::Joint& j){return j.update(p,b);});
}
D6Status TreeWorld::reroute(H id,d6::Backend b) noexcept {
    return use(id,[&](d6::Joint& j){return j.setBackend(b);});
}
D6Status TreeWorld::enable(H id,bool e) noexcept {
    return use(id,[&](d6::Joint& j){return j.setEnabled(e);});
}
D6Status TreeWorld::repair(H id) noexcept {
    return use(id,[&](d6::Joint& j){return j.repair();});
}
D6Status TreeWorld::sleep(H id) noexcept {
    return use(id,[&](d6::Joint& j){return j.sleep();});
}
D6Status TreeWorld::wake(H id) noexcept {
    return use(id,[&](d6::Joint& j){return j.wake();});
}
D6Status TreeWorld::thresholds(H id,btScalar f,btScalar t) noexcept {
    return use(id,[&](d6::Joint& j){return j.setBreakForce(f,t);});
}
D6Status TreeWorld::capacity(H id,unsigned n) noexcept {
    return use(id,[&](d6::Joint& j){return j.setHistoryCapacity(n);});
}
D6Status TreeWorld::history(H id,std::vector<d6::ImpulseSample>& v) noexcept {
    return use(id,[&](d6::Joint& j){return j.history(v);});
}
D6Status TreeWorld::info(H id,d6::JointInfo& out) noexcept {
    return use(id,[&](d6::Joint& j){return j.info(out);});
}
D6Status TreeWorld::frame(H id,unsigned i,d6::FrameSpace space,D6Pose& p) noexcept {
    return use(id,[&](d6::Joint& j){return j.frame(i,space,p);});
}
D6Status TreeWorld::rows(H id,D6InputV1& in,D6BatchV1& out) noexcept {
    return use(id,[&](d6::Joint& j){return j.lastPrepared(in,out);});
}
D6Status TreeWorld::save() noexcept {
    return access([&](Impl& c)->D6Status{
        c.collect();auto next=std::make_unique<Impl::Snapshot>();
        if(auto rc=next->capture(*this,c,false))return rc;
        c.saved=std::move(next);return D6_OK;
    });
}
D6Status TreeWorld::restore() noexcept {
    return access([&](Impl& c)->D6Status{
        if(!c.saved)return d6::D6_NO_SAMPLE;
        if(!c.saved->matches(*this,c))return D6X_STALE;
        Impl::Snapshot undo;
        if(auto rc=undo.capture(*this,c,false))return rc;
        try{if(c.saved->apply(*this,c))return D6_OK;}catch(...){}
        c.counters.poisoned=true;
        if(undo.apply(*this,c))c.counters.poisoned=false;
        return D6_INTERNAL;
    });
}
D6Status TreeWorld::protect(bool on) noexcept {
    return access([&](Impl& c)->D6Status{
        if(on){c.collect();Impl::Snapshot probe;if(auto rc=probe.capture(*this,c,true))return rc;}
        c.counters.protectedSteps=on;return D6_OK;
    });
}
D6Status TreeWorld::stats(TreeStats& out) noexcept {
    if(!ctx_)return D6_NOT_LOADED;
    if(ctx_->thread!=std::this_thread::get_id() || ctx_->inside)return D6_BUSY;
    out=ctx_->counters;return D6_OK;
}
D6Status TreeWorld::step(btScalar dt,uint32_t n,Accept accept,void* user) noexcept {
    return access([&](Impl& c)->D6Status{
        if(!(dt>0) || !std::isfinite(dt) || !n)return D6_INVALID;
        auto& counts=c.counters;
        if(accept && !counts.protectedSteps)return D6_UNSUPPORTED;
        c.collect();
        for(uint32_t i=0;i<n;++i){
            Impl::Snapshot undo;
            if(counts.protectedSteps)if(auto rc=undo.capture(*this,c,true))return rc;
            D6Status rc=D6_INTERNAL;
            try{
                rc=c.run(*this,dt);
                if(!rc && accept && !accept(user,i))rc=d6::D6_HOST_REJECTED;
            }catch(...){rc=D6_INTERNAL;}
            if(rc){
                ++counts.rejected;
                if(counts.protectedSteps){
                    counts.poisoned=true;
                    if(!undo.apply(*this,c))return D6_INTERNAL;
                    counts.poisoned=false;++counts.rolledBack;
                }
                return rc;
            }
            ++counts.committed;
        }
        return D6_OK;
    });
}
int TreeWorld::stepSimulation(btScalar dt,int n,btScalar fixed){
    if(!ctx_)return btPhysXArticulationDynamicsWorld::stepSimulation(dt,n,fixed);
    if(n<0 || (n && fixed!=dt))return 0;
    return step(dt)==D6_OK?1:0;
}
