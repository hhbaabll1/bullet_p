// Compiled inside the pinned V2 binding's private namespace. Only host values
// cross this boundary. No callback calls an external solver or edits any row.
struct Traced {
    Owned* entry;
    uint64_t id;
    uint32_t route;
    uint64_t completed;
    unsigned cursor=0;
};
struct TraceObserver final:btSolverHooks {
    std::vector<Traced> slots;
    std::map<const btTypedConstraint*,size_t> owners;
    std::map<uint64_t,size_t> ids;
    D6PTraceV2* trace=nullptr;
    btSolverRowKey identify(const btTypedConstraint& c,int source) override {
        auto p=owners.find(&c);
        if(p==owners.end())return {};
        return {slots[p->second].id,uint64_t(source)+1};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b) override {
        if(e.kind!=BT_HOOK_PREPARED && e.kind!=BT_HOOK_AFTER && e.kind!=BT_HOOK_WRITEBACK)return true;
        if(!trace || e.phase<0 || e.phase>2)return false;
        for(auto& s:slots)s.cursor=0;
        for(int j=0;j<b.size();++j) {
            btSolverRowSample row;
            if(!b.read(j,row))return false;
            auto it=ids.find(row.key.owner);
            if(it==ids.end())return false;
            auto& s=slots[it->second];
            auto& t=trace[it->second];
            auto& a=t.input;
            const unsigned k=s.cursor++;
            if(k>=D6PREP_MAX_ROWS || unsigned(row.source)>=D6PREP_MAX_ROWS ||
               row.key.row!=unsigned(row.source)+1 || unsigned(e.backend)!=t.backend)return false;
            if(e.kind==BT_HOOK_PREPARED) {
                if(k!=a.count)return false;
                t.group=e.group;t.native_float=e.nativeFloat;t.interleaved=e.interleaved;
                a.backend_to_active[k]=unsigned(row.source);
                ++a.count;
                for(int side=0;side<2;++side)for(int v=0;v<3;++v) {
                    t.prepared[k][side*6+v]=row.linear[side][v];
                    t.prepared[k][side*6+3+v]=row.angular[side][v];
                }
            } else {
                if(e.group!=t.group || k>=a.count || a.backend_to_active[k]!=unsigned(row.source))return false;
                if(e.kind==BT_HOOK_AFTER) {
                    if(!k)++t.iterations;
                    a.phases|=1u<<e.phase;
                    a.total[e.phase][k]=row.impulse;
                } else {
                    t.final_total[k]=row.impulse;
                    t.sampled=1;
                }
            }
        }
        for(size_t i=0;i<slots.size();++i)
            if(slots[i].cursor && slots[i].cursor!=trace[i].input.count)return false;
        return true;
    }
    D6Status finish() {
        for(size_t i=0;i<slots.size();++i) {
            auto& s=slots[i];
            auto& t=trace[i];
            auto& j=s.entry->joint;
            d6::JointInfo x;
            if(auto rc=j.info(x))return rc;
            if(x.lastStatus)return x.lastStatus;
            if(x.id!=s.id || backend(x.backend)!=s.route || x.completed<=s.completed)return D6X_NO_SAMPLE;
            t.revision=x.revision;t.completed=s.completed=x.completed;
            if(auto rc=j.lastPlan(t.plan))return rc;
            if(t.plan.active.count && (!t.sampled || !t.input.phases))return D6X_NO_SAMPLE;
            if(auto rc=s.entry->projection.project(&t.plan,sizeof(t.plan),&t.input,sizeof(t.input),
                                                    &t.result,sizeof(t.result)))return rc;
        }
        return D6_OK;
    }
};

D6Status mappedStep(H w,const D6XStepV2* p,uint32_t n,const H* handles,uint32_t count,
                    D6PTraceV2* out,uint32_t bytes,uint32_t capacity) {
    if(!handles || !count || !out)return D6_INVALID;
    if(bytes!=sizeof(*out))return D6_BUFFER_SIZE;
    return drive(w,p,n,[&](Context& c,const D6XStepV2& request,btScalar dt)->D6Status {
        const uint64_t need=uint64_t(count)*request.substeps;
        if(need>capacity || need>SIZE_MAX/sizeof(*out))return D6_CAPACITY;
        TraceObserver watch;
        for(unsigned k=0;k<count;++k) {
            auto it=c.joints.find(handles[k]);
            if(it==c.joints.end() || !it->second.joint.alive())return D6X_STALE;
            auto& e=it->second;
            if(!e.projection.project)return D6_UNSUPPORTED;
            d6::JointInfo info;
            if(auto rc=e.joint.info(info))return rc;
            if(!info.enabled || info.broken)return D6X_NO_SAMPLE;
            auto* owner=e.joint.coordinate();
            if(!owner || !owner->getPhysXTgsSettings().m_disablePreprocessing)return d6::D6_HOST_REJECTED;
            if(!watch.owners.emplace(owner,k).second || !watch.ids.emplace(info.id,k).second)return D6_INVALID;
            watch.slots.push_back({&e,info.id,backend(info.backend),info.completed});
        }
        std::vector<D6PTraceV2> buffer(size_t(need),D6PTraceV2{});
        for(uint32_t i=0;i<request.substeps;++i) {
            watch.trace=buffer.data()+size_t(i)*count;
            for(unsigned k=0;k<count;++k) {
                auto& v=watch.trace[k];
                auto& s=watch.slots[k];
                v.version=D6P_ABI_V2;v.size=sizeof v;v.id=s.id;v.backend=s.route;v.substep=i+1;
                const auto* owner=s.entry->joint.coordinate();
                if(!owner)return D6X_STALE;
                v.disabled_host_preprocessing=owner->getPhysXTgsSettings().m_disablePreprocessing;
                if(!v.disabled_host_preprocessing)return d6::D6_HOST_REJECTED;
                v.input.version=D6P_ABI_V2;v.input.size=sizeof v.input;
            }
            if(btStepWithSolverHooks(c.world,watch,dt,1,dt)!=1) {
                if(auto rc=c.world.lastStatus())return rc;
                return d6::D6_HOST_REJECTED;
            }
            if(auto rc=watch.finish())return rc;
        }
        std::memcpy(out,buffer.data(),sizeof(*out)*size_t(need));
        return D6_OK;
    });
}
