// Bounded copies only. Solvers never consume these observations.
struct Record {
    D6HFEvent e{};
    Image images[3];
    unsigned passes=0;
    std::vector<D6HFRow> rows;
};
struct Journal {
    D6HFOutcome result{};
    std::vector<Record> data;
    std::map<const void*,uint64_t> owners;
    unsigned substep=0,group=0,rowBudget=0,cellBudget=0;
    void start(const D6HOptions& opt){
        const uint64_t next=result.generation+1;
        result={};result.version=D6HF_ABI_V2;result.size=sizeof result;
        result.generation=next?next:1;
        result.backend=opt.backend;result.assembly=opt.assembly;result.capture=opt.capture;
        data.clear();owners.clear();substep=group=0;
        rowBudget=D6HF_ROW_LIMIT;cellBudget=D6HF_CELL_LIMIT;
    }
    void complete(const D6OStats& stats,D6Status rc,bool done){
        result.stats=stats;result.status=rc;result.completed_call=done;
    }
    void open(D6HFEvent& e,unsigned phase,bool bridge,bool scaled,unsigned budget,unsigned n){
        e={};e.version=D6HF_ABI_V2;e.size=sizeof e;e.generation=result.generation;
        e.substep=substep;e.group=group;e.phase=phase;e.backend=result.backend;e.assembly=result.assembly;
        e.bridge=bridge;e.scaled=scaled;e.budget=budget;e.full_rows=n;
    }
    void publish(Record& rec,const Image (&img)[2],bool complete){
        auto& e=rec.e;
        ++result.events;result.failed_calls+=e.failed;result.rejected_candidates+=e.rejected;
        result.fallbacks+=e.fallback;result.scaled_fallbacks+=e.fallback*e.scaled;
        if(result.dropped || data.size()>=D6HF_RECORD_LIMIT){++result.dropped;return;}
        if(result.capture && complete){
            if(!e.rows_valid)++result.missing_rows;
            for(int k=0;k<(e.split_called?3:2);++k){
                const bool saved=k==1 && e.split_called;
                const auto& source=saved?rec.images[1]:img[k==2?1:k];
                const auto n=unsigned(source.n);
                if(n && n<=cellBudget/n)try{
                    if(!saved)rec.images[k]=source;
                    e.matrix_mask|=1u<<k;cellBudget-=n*n;
                    continue;
                }catch(const std::bad_alloc&){}
                if(!k || e.calls){rec.images[k]=Image{};++result.missing_matrices;}
            }
        }
        try{data.emplace_back(std::move(rec));++result.stored;}
        catch(const std::bad_alloc&){++result.dropped;}
    }
    D6Status get(const wire::Command& cmd,wire::Reply& r) const {
        if(!result.generation)return D6H_NO_CALL;
        if(cmd.op==wire::Outcome){r.put(result);return D6_OK;}
        if(cmd.id!=result.generation)return D6X_STALE;
        if(cmd.action>=data.size())return cmd.action<result.events?D6Status(D6H_NO_CALL):D6Status(D6_INVALID);
        const auto& rec=data[cmd.action];
        if(cmd.op==wire::Event){r.put(rec.e);return D6_OK;}
        if(cmd.op==wire::Row){
            if(!rec.e.rows_valid)return D6H_NO_CALL;
            if(cmd.row>=rec.rows.size())return D6_INVALID;
            r.put(rec.rows[cmd.row]);return D6_OK;
        }
        if(cmd.space>D6HF_SPLIT)return D6_INVALID;
        const auto& m=rec.images[cmd.space];
        const auto n=unsigned(m.n),i=cmd.row,j=cmd.col;
        if(!n)return D6H_NO_CALL;
        if(i>=n || j>=n)return D6_INVALID;
        r.put(D6HCell{D6H_ABI_V2,sizeof(D6HCell),n,m.a[i*n+j],m.rhs[i],m.lo[i],m.hi[i],m.seed[i],m.sol[i],m.dep[i]});
        return D6_OK;
    }
};
