// Diagnostic sidecar for the frozen eight loaded triplets. No overrides or seed writes.
constexpr int Count=8;
using ns_t=long long;
ns_t tickNs(){
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}
int treatment;
FILE* framesOut;
FILE* rowsOut;
FILE* eventsOut;
struct Mark{
    btSolverEvent ev;
    int count;
    ns_t enter,leave;
};
struct Last{
    bool prepared=false,done=false;
    double final=0;
    double rhs[3]={},diag[3]={};
    bool before[3]={};
};
struct Watch final:btSolverHooks{
    std::map<const btTypedConstraint*,unsigned> names;
    std::vector<Mark> marks;
    btSolverBatch old;
    Last active[Count];
    bool completeOK=false;
    Watch(){marks.reserve(512);}
    void reset(){
        marks.clear();completeOK=false;
        for(auto& r:active)r=Last{};
    }
    btSolverRowKey identify(const btTypedConstraint& c,int s)override{
        auto it=names.find(&c);
        if(it==names.end() || s<0)throw std::runtime_error("unknown constraint");
        return btSolverRowKey(it->second,unsigned(s)+1);
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b)override{
        const auto t=tickNs();
        if(old.valid() || !b.valid() || b.size()<=0)return false;
        old=b;
        if(e.phase<0 || e.phase>2)return false;
        for(int j=0;j<b.size();++j){
            btSolverRowSample v;
            if(!b.read(j,v) || !v.key.owner || v.key.row!=unsigned(v.source+1))return false;
            if(v.key.owner>Count)continue;
            if(v.source!=0)return false;
            auto& a=active[v.key.owner-1];
            if(e.kind==BT_HOOK_PREPARED){
                if(a.prepared)return false;
                a.prepared=true;
            }
            if(e.kind==BT_HOOK_BEFORE){
                a.rhs[e.phase]=v.rhs;a.diag[e.phase]=v.diagonal;a.before[e.phase]=true;
            }
            if(e.kind==BT_HOOK_WRITEBACK){a.done=true;a.final=v.impulse;}
        }
        marks.push_back({e,b.size(),t,0});marks.back().leave=tickNs();
        return true;
    }
    void complete(bool ok,int steps)override{completeOK=ok && steps==1;}
    void emit(int sample,int frame,ns_t start,ns_t end,ns_t preview){
        ns_t pre=0,si=0,tgs=0,post=0,callbacks=0,remaining=0;
        if(treatment==1){
            REQUIRE(completeOK && !old.valid() && old.size()==0 && !marks.empty());
            std::map<unsigned,ns_t> begins;
            ns_t last=0;
            for(auto& m:marks){
                auto& e=m.ev;
                if(!sample)std::fprintf(eventsOut,"%d,%d,%u,%d,%d,%d,%d,%d,%lld,%lld\n",
                    frame,e.backend,e.group,e.kind,e.phase,e.iteration,int(e.interleaved),m.count,m.enter-start,m.leave-start);
                callbacks+=m.leave-m.enter;
                if(!pre && e.kind==BT_HOOK_PREPARED)pre=m.enter-start;
                if(e.kind==BT_HOOK_BEFORE)REQUIRE(begins.emplace(e.group,m.leave).second);
                if(e.kind==BT_HOOK_AFTER){
                    auto it=begins.find(e.group);REQUIRE(it!=begins.end());
                    (e.backend==BT_HOOK_SI?si:tgs)+=m.enter-it->second;
                    begins.erase(it);
                }
                if(e.kind==BT_HOOK_WRITEBACK)last=m.leave;
            }
            REQUIRE(pre && last && begins.empty());post=end-last;
            remaining=end-start-pre-post-si-tgs-callbacks;
            REQUIRE(remaining>=0);
            for(int n=0;n<Count;++n){
                auto& a=active[n];
                REQUIRE(a.prepared && a.done);
                if(!sample)std::fprintf(rowsOut,"%d,%d,%.17g,%d,%.17g,%.17g,%d,%.17g,%.17g,%d,%.17g,%.17g\n",
                    frame,n+1,a.final,int(a.before[0]),a.rhs[0],a.diag[0],int(a.before[1]),a.rhs[1],a.diag[1],int(a.before[2]),a.rhs[2],a.diag[2]);
            }
        }
        std::fprintf(framesOut,"%d,%d,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld\n",
            sample,frame,end-start,preview,pre,si,tgs,post,callbacks,remaining);
    }
};
struct Call{
    H id;const D6XStepV2* step;D6Status code;
    static int advance(void* p){
        auto& c=*static_cast<Call*>(p);
        c.code=host.step(c.id,c.step,sizeof(*c.step));
        return c.code==D6_OK?1:-1;
    }
};
void detailRow(int frame,int n,const D6KTraceV2& t){
    const auto& m=t.map;const auto& d=t.rows[0];
    REQUIRE(m.sampled && m.id==unsigned(n+1) && m.completed==unsigned(frame+1));
    REQUIRE(m.result.source_count==1 && m.result.active_count==1 && m.result.backend_to_active[0]==0);
    REQUIRE(d.slot==0 && d.ready && m.result.sorted_to_source[0]==0);
    std::fprintf(rowsOut,"%d,%d,%u,%llu,%llu,%u,%u,%u,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
        frame,n+1,m.backend,(unsigned long long)m.revision,(unsigned long long)m.completed,m.input.phases,
        d.slot,d.position_count,d.velocity_count,m.result.active_count,d.response,d.initial_speed,d.position_rhs,d.velocity_rhs,
        d.inverse_diagonal,d.cfm,d.lower,d.upper,d.position_impulse,d.velocity_impulse,m.final_total[0],
        d.rhs[0],d.diagonal[0],d.rhs[1],d.diagonal[1],d.rhs[2],d.diagonal[2]);
}
