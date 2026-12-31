// IPC consumer for the fault-only worker. The selector is not a public backend option.
#include <d6hf/fallback.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <algorithm>

namespace {
using H = D6XHandle;
D6XApiV2 api{};
D6XOriginalV2 scene{};
D6HApiV2 hist{};
D6HFApiV2 hf{};
H session{};
FILE* output=nullptr;
unsigned backend,assembly,scaled,reduce,target,kind,step,phase,records,cases,si,scaledSI,rejected,passive;
#define CHECK(x) do{ if(!(x)){std::fprintf(stderr,"line %d: %s\n", __LINE__,#x); throw std::runtime_error("check");} }while(0)
#define OK(x) do{auto rc_=(x);if(rc_!=D6_OK){std::fprintf(stderr,"line %d: %s status=%d\n",__LINE__,#x,int(rc_));throw std::runtime_error("api");}}while(0)
bool near(float a,float b) {return std::abs(a-b)<=2e-6f;}
struct Trial {
    H w=0;
    Trial(){
        D6OWorld world{};D6OBody b{};D6OJoint j{};
        OK(scene.defaults(&world,sizeof world,&b,sizeof b,&j,sizeof j));
        world.flags=0;world.gravity={};
        world.position_iterations=world.velocity_iterations=64;
        D6HOptions opt{};
        opt.version=D6H_ABI_V2;opt.size=sizeof opt;opt.backend=backend;
        opt.assembly=assembly;opt.capture=1;opt.reduce=reduce;
        opt.custom_newton=0;
        opt.line_search_iterations=int(100+10*target+kind);
        OK(hist.create(session,&world,sizeof world,&opt,sizeof opt,&w));
        b.id=1;b.mass=2;b.linear.x=.75f;b.mask=0;b.flags=D6O_NEVER_SLEEP;
        OK(scene.add_body(w,&b,sizeof b));
        j.id=11;j.bodies[0]=1;j.options=D6O_SNAPSHOT;
        auto& p=j.desc;
        p.axis[0].motion=D6_LIMITED;p.axis[0].lower=p.axis[0].upper=0;
        if(scaled)p.mass_scale.linear0=.5f;
        // The compressed opposed pair has an unbounded signed domain.
        // The transverse row supplies a genuine finite upper limit.
        if(kind==3){
            p.axis[1].motion=D6_FREE;p.limits_are_forces=1;
            p.axis[1].drive={0,64,8,0,1};p.axis[1].target_velocity=0;
        }
        OK(scene.add_joint(w,&j,sizeof j));
    }
    ~Trial(){if(w)scene.destroy(w);}
    void close(){OK(scene.destroy(w));w=0;}
};
void run(){
    Trial t;H w=t.w;
    D6HFOutcome previous{};
    for(step=1;step<=2;++step){
        // A different, nonzero initial velocity exposes leaked impulses on retry.
        const float speed=step==1?.75f:-.5f;
        if(step==2){
            D6OChange c{};c.version=D6X_ABI_V2;c.size=sizeof c;c.id=1;c.action=D6O_VELOCITY;c.linear.x=speed;
            OK(scene.change(w,&c,sizeof c));
        }
        const bool injected=step==1 && (kind==1 || reduce);
        if(step==1 && !injected)++passive;
        D6OStep tick{D6H_ABI_V2,sizeof tick,1.f/128,1.f/128,0,0};
        D6OStats st{};auto rc=scene.step(w,&tick,sizeof tick,&st,sizeof st);
        D6HFOutcome o{}; OK(hf.outcome(w,&o,sizeof o));
        D6HTrace legacy{}; OK(hist.trace(w,&legacy,sizeof legacy));
        CHECK(rc==D6Status(injected?int(D6H_FALLBACK):int(D6_OK)) && o.status==rc && o.completed_call);
        if(injected){
            CHECK(st.completed==0 && st.total==0 && st.requested==0);
            st=o.stats; // rejected status leaves legacy output untouched
        }
        CHECK(st.completed==1 && st.total==step && st.position_phases==1 && st.velocity_phases==1);
        CHECK(o.stats.completed==st.completed && o.stats.total==st.total && o.stats.requested==st.requested);
        CHECK(o.backend==backend && o.assembly==assembly && o.capture && o.events==2 && o.stored==2 &&
              !o.dropped && !o.missing_matrices && !o.missing_rows);
        CHECK(o.fallbacks==unsigned(injected) && legacy.fallbacks==o.fallbacks);
        CHECK(o.scaled_fallbacks==unsigned(injected && scaled));
        CHECK(o.failed_calls==unsigned(injected && kind==1));
        CHECK(o.rejected_candidates==unsigned(injected && kind!=1) && legacy.rejected_candidates==o.rejected_candidates);
        CHECK(legacy.failed_reductions==unsigned(injected && reduce));
        CHECK(legacy.fast==1-assembly && legacy.multiply==assembly);
        if(step==2){
            CHECK(o.generation!=previous.generation);
            D6HFEvent stale{};stale.budget=177;
            CHECK(hf.event(w,previous.generation,0,&stale,sizeof stale)!=D6_OK && stale.budget==177);
        }
        previous=o;
        D6OState body{};OK(scene.state(w,1,&body,sizeof body));
        CHECK(near(body.linear.x,0) && near(body.linear.y,0) && near(body.pose.p.x,0));
        float position[3]{};
        for(phase=0;phase<2;++phase){
            const bool hit=injected && target==phase;
            D6HFEvent e{};OK(hf.event(w,o.generation,phase,&e,sizeof e));
            const auto& p=legacy.phase[phase];
            const unsigned n=kind==3?3u:2u;
            CHECK(e.generation==o.generation && e.phase==phase && e.backend==backend && e.assembly==assembly);
            CHECK(e.bridge && e.scaled==scaled && e.calls==1 && e.rows_valid && e.budget==64);
            // At the origin with exactly opposite hard rows both stages qualify.
            CHECK(e.full_rows==n && e.backend_rows==n-reduce && e.removed==reduce);
            CHECK(p.calls==e.calls && p.full_rows==e.full_rows && p.backend_rows==e.backend_rows);
            CHECK(p.failed==unsigned(hit && kind==1) && p.solver_status==unsigned(hit && kind==1?2:1));
            CHECK(e.failed==p.failed && e.rejected==unsigned(hit && kind!=1));
            CHECK(bool(e.accepted)==!hit && bool(p.valid)==!hit && bool(e.fallback)==hit);
            CHECK(e.route==unsigned(hit?(scaled?D6HF_SCALED_SI:D6HF_SI):D6HF_MATRIX));
            CHECK(e.reason==unsigned(hit?(kind==1?D6HF_BACKEND_FAILED:D6HF_REJECTED):D6HF_ACCEPTED));
            if(hit){if(scaled)++scaledSI;else ++si;if(kind!=1)++rejected;}
            float seedNet=0,appliedNet=0,driver=0;
            unsigned rowMask=0,pairs=0,bounded=0;
            for(unsigned i=0;i<n;++i){
                D6HFRow row{};D6HCell src{};
                OK(hf.row(w,o.generation,phase,i,&row,sizeof row));
                OK(hf.cell(w,o.generation,phase,D6H_ORIGINAL,i,i,&src,sizeof src));
                CHECK(row.joint==11 && row.local_row>=0 && unsigned(row.local_row)<n);
                const unsigned local=unsigned(row.local_row);
                CHECK(!(rowMask&(1u<<local)));rowMask|=1u<<local;
                CHECK(src.dimension==n && src.seed==row.seed && std::isfinite(row.applied));
                CHECK(row.applied>=src.lower && row.applied<=src.upper);
                if(phase==0){CHECK(row.seed==0);position[local]=row.applied;}
                else CHECK(row.seed==position[local]);
                // Candidate rejection leaves the original MLCP totals untouched.
                // The accepted solution is then read from the actual SI rows.
                if(hit)CHECK(src.solution==src.seed);
                else CHECK(near(row.applied,src.solution));
                if(src.lower==0 && src.upper>1e10f){
                    CHECK(near(src.a,scaled?.25f:.5f));
                    float sign=pairs? -1.f:1.f;
                    seedNet+=sign*row.seed;appliedNet+=sign*row.applied;++pairs;
                }else{CHECK(src.lower<0 && src.upper<1e10f);++bounded;driver=row.applied;}
            }
            CHECK(pairs==2 && bounded==unsigned(kind==3) && near(driver,0));
            const float expected=std::abs(speed)*(scaled?4.f:2.f);
            CHECK(near(std::abs(appliedNet),expected));
            CHECK(near(std::abs(seedNet),phase?expected:0.f));
            bool dirty=false;
            for(unsigned i=0;i<e.backend_rows;++i){
                D6HCell cell{};OK(hf.cell(w,o.generation,phase,D6H_BACKEND,i,i,&cell,sizeof cell));
                CHECK(cell.dimension==e.backend_rows);
                if(kind==2 && std::isnan(cell.solution))dirty=true;
                if(kind==3 && cell.solution>cell.upper)dirty=true;
            }
            if(kind!=1)CHECK(dirty==hit);
            std::fprintf(output,"%u,%u,%u,%u,%u,%u,%u,%u,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.9g,%.9g,%.9g,%.9g\n",
                backend,assembly,scaled,reduce,target,kind,step,phase,int(rc),o.completed_call,e.full_rows,e.backend_rows,
                e.failed,e.rejected,e.fallback,e.route,e.reason,e.accepted,e.rows_valid,unsigned(dirty),
                seedNet,appliedNet,driver,body.linear.x);
            ++records;
        }
    }
    t.close();++cases;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);output=std::fopen(argv[2],"w");CHECK(output);
    std::fprintf(output,"backend,assembly,scaled,reduce,target,kind,step,phase,status,completed,full,actual,failed,rejected,fallback,route,reason,accepted,rows_valid,bad_candidate,seed_net,applied_net,driver,vx\n");
    H m=0;OK(d6h_query(D6H_ABI_V2,sizeof api,&api));OK(api.open(argv[1],std::strlen(argv[1]),&m));
    OK(api.acquire(m,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_ORIGINAL,D6H_ABI_V2,sizeof scene,&scene));
    OK(api.extension(session,D6H_EXT_HISTORY,D6H_ABI_V2,sizeof hist,&hist));
    OK(api.extension(session,D6HF_EXT_FALLBACK,D6HF_ABI_V2,sizeof hf,&hf));
    for(backend=1;backend<=2;++backend)for(assembly=0;assembly<=1;++assembly)
    for(scaled=0;scaled<=1;++scaled)for(reduce=0;reduce<=1;++reduce)
    for(target=0;target<=1;++target)for(kind=1;kind<=3;++kind)run();
    CHECK(cases==96 && records==384 && si==32 && scaledSI==32 && rejected==32 && passive==32);
    kind=4;unsigned aborted=0;
    for(backend=1;backend<=2;++backend)for(assembly=0;assembly<=1;++assembly)
    for(scaled=0;scaled<=1;++scaled)for(reduce=0;reduce<=1;++reduce)
    for(target=0;target<=1;++target){
        Trial t;
        D6OStep tick{D6H_ABI_V2,sizeof tick,1.f/128,1.f/128,0,0};
        D6OStats st{};auto rc=scene.step(t.w,&tick,sizeof tick,&st,sizeof st);
        D6HFOutcome o{};OK(hf.outcome(t.w,&o,sizeof o));
        CHECK(rc==D6_SOURCE_REJECTED && o.status==rc && !o.completed_call && !o.fallbacks);
        CHECK(o.events==target+1 && !o.stats.completed);
        D6HFEvent e{};OK(hf.event(t.w,o.generation,target,&e,sizeof e));
        CHECK(e.calls==1 && e.phase==target && !e.accepted && !e.rows_valid && !e.matrix_mask);
        CHECK(e.reason==D6HF_ABORTED && e.route==D6HF_NONE && !e.fallback);
        t.close();++aborted;
    }
    CHECK(aborted==32);
    OK(api.release(session));OK(api.close(m));OK(api.can_unload());
    CHECK(!std::ferror(output) && !std::fclose(output));
    std::puts("FAULT59 PASS worlds=96 phases=384 SI=32 scaled_SI=32 rejected=32 passive=32 aborts=32");
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"fault59 backend=%u assembly=%u scaled=%u reduce=%u target=%u kind=%u step=%u phase=%u cases=%u records=%u %s\n",
        backend,assembly,scaled,reduce,target,kind,step,phase,cases,records,e.what());
    return 1;
}
