// Installed ABI only. Verify the optional audit view against the physical
// D6 diagnostics, including the point at which bounded capture stops.
#include <d6hf/fallback.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <thread>

namespace {
using H=D6XHandle;
constexpr float dt=1.f/128;
constexpr uint64_t jid=UINT64_C(0x100000002);
unsigned cases=0,index59=0;
D6XApiV2 api{};
D6XOriginalV2 scene{};
D6HApiV2 hist{};
D6HFApiV2 hf{};
H session=0;
FILE* out=nullptr;
#define REQUIRE(x) do { if(!(x)){std::fprintf(stderr,"case=%u event=%u line=%d %s\n",cases,index59,__LINE__,#x);throw std::runtime_error("check");} } while(0)
#define OK(x) do { auto rc_=(x); if(rc_!=D6_OK){std::fprintf(stderr,"case=%u event=%u line=%d %s status=%d\n",cases,index59,__LINE__,#x,int(rc_));throw std::runtime_error("status");} } while(0)
struct Close {
    H w=0;
    ~Close(){if(w)scene.destroy(w);}
};
bool sameCell(const D6HCell& a,const D6HCell& b){
    return a.dimension==b.dimension && a.a==b.a && a.rhs==b.rhs &&
           a.lower==b.lower && a.upper==b.upper && a.seed==b.seed &&
           a.solution==b.solution && a.dependency==b.dependency;
}
void run(unsigned backend,unsigned assembly,unsigned capture,float threshold,int n){
    const bool matrix=backend!=D6H_PGS;
    index59=0;
    D6OWorld world{};D6OBody body{};D6OJoint joint{};
    OK(scene.defaults(&world,sizeof world,&body,sizeof body,&joint,sizeof joint));
    world.flags=world.solver_mode=0;world.gravity={};
    world.position_iterations=backend==D6H_MATRIX_PGS?1:32;
    world.velocity_iterations=backend==D6H_MATRIX_PGS?2:24;
    D6HOptions opt{};opt.size=sizeof opt;opt.version=D6H_ABI_V2;
    opt.backend=backend;opt.assembly=assembly;opt.capture=capture;opt.pgs_threshold=threshold;
    Close keeper;
    H& w=keeper.w;
    OK(hist.create(session,&world,sizeof world,&opt,sizeof opt,&w));
    D6HFOutcome a{};a.events=123;
    REQUIRE(hf.outcome(w,&a,sizeof a)==D6H_NO_CALL && a.events==123);
    REQUIRE(hf.outcome(w,&a,sizeof a-1)==D6_BUFFER_SIZE && a.events==123);
    REQUIRE(hf.outcome(w,nullptr,sizeof a)==D6_INVALID);
    body.id=1;body.mass=2;body.mask=0;body.flags=D6O_NEVER_SLEEP;
    body.gyro=0;body.linear={};body.linear_damping=0;
    joint.id=jid;joint.bodies[1]=body.id;
    joint.desc.limits_are_forces=1;joint.desc.axis[0].motion=D6_FREE;
    joint.desc.axis[0].drive={0,128,8,0,1};
    joint.desc.axis[0].target_velocity=24;
    OK(scene.add_body(w,&body,sizeof body));
    OK(scene.add_joint(w,&joint,sizeof joint));
    D6OStep step{D6X_ABI_V2,sizeof step,n*dt,dt,n,0};
    D6OStats stats{};
    OK(scene.step(w,&step,sizeof step,&stats,sizeof stats));
    OK(hf.outcome(w,&a,sizeof a));
    REQUIRE(a.version==D6HF_ABI_V2 && a.size==sizeof a && a.generation);
    REQUIRE(a.completed_call && a.status==D6_OK && !a.fallbacks &&
            !a.scaled_fallbacks && !a.failed_calls && !a.rejected_candidates);
    REQUIRE(a.backend==backend && a.assembly==assembly && a.capture==capture);
    REQUIRE(stats.completed==unsigned(n) && a.stats.completed==stats.completed &&
            a.stats.total==stats.total && a.stats.requested==n &&
            a.stats.position_phases==unsigned(n) && a.stats.velocity_phases==unsigned(n));
    const unsigned count=matrix?2u*n:0u;
    const unsigned stored=count>D6HF_RECORD_LIMIT?unsigned(D6HF_RECORD_LIMIT):count;
    REQUIRE(a.events==count && a.stored==stored && a.dropped==count-stored);
    D6HTrace trace{};OK(hist.trace(w,&trace,sizeof trace));
    REQUIRE(!trace.fallbacks && trace.fast==(matrix && !assembly?unsigned(n):0u) &&
            trace.multiply==(matrix && assembly?unsigned(n):0u));
    for(const auto& p:trace.phase)REQUIRE(p.calls==(matrix?unsigned(n):0u) && !p.failed);
    D6OResult result{};OK(scene.result(w,jid,&result,sizeof result));
    REQUIRE(result.rows_valid && result.count==1 && result.source_count==1);
    D6OState state{};OK(scene.state(w,1,&state,sizeof state));
    const float vx=state.linear.x;
    // A saturated 8 N motor on 2 kg. This checks that audit truncation
    // never truncates real work, and identifies the final physical frame.
    REQUIRE(std::isfinite(vx) && std::abs(std::abs(vx)-float(n)*4*dt)<2e-5f);
    D6HFEvent invalid{};invalid.substep=999;
    REQUIRE(hf.event(w,a.generation,a.stored,&invalid,sizeof invalid)!=D6_OK && invalid.substep==999);
    REQUIRE(hf.event(w,a.generation,0,&invalid,sizeof invalid-1)==D6_BUFFER_SIZE && invalid.substep==999);
    unsigned read=0,met=0,unmet=0,converged=0;
    float position=0;
    for(unsigned i=0;i<a.stored;++i){
        index59=i;
        D6HFEvent e{};
        OK(hf.event(w,a.generation,i,&e,sizeof e));
        REQUIRE(e.generation==a.generation && e.backend==backend && e.assembly==assembly &&
                e.phase==i%2 && e.group>0 && e.substep==i/2+1);
        REQUIRE(e.bridge && !e.scaled && e.calls==1 && e.full_rows==1 && e.backend_rows==1);
        REQUIRE(e.accepted && !e.failed && !e.rejected && !e.fallback && !e.removed &&
                e.route==D6HF_MATRIX && e.reason==D6HF_ACCEPTED);
        REQUIRE(e.budget==unsigned(e.phase?world.velocity_iterations:world.position_iterations));
        if(backend==D6H_MATRIX_PGS){
            REQUIRE(std::isfinite(e.pgs_residual) && e.pgs_residual>=0);
            REQUIRE(e.pgs_threshold_met==unsigned(e.pgs_residual<threshold));
            if(e.pgs_threshold_met)++met;else ++unmet;
        }else{
            REQUIRE(e.newton_status==3 && e.residual_valid &&
                    std::isfinite(e.residual) && e.residual<=e.threshold);
            ++converged;
        }
        D6HFRow row{};row.local_row=-33;
        D6HCell raw{},actual{},last{};raw.dimension=54321;
        if(!capture){
            REQUIRE(!e.rows_valid && !e.matrix_mask);
            REQUIRE(hf.row(w,a.generation,i,0,&row,sizeof row)==D6H_NO_CALL && row.local_row==-33);
            REQUIRE(hf.cell(w,a.generation,i,0,0,0,&raw,sizeof raw)==D6H_NO_CALL && raw.dimension==54321);
            continue;
        }
        REQUIRE(e.rows_valid && (e.matrix_mask&3u)==3u);
        OK(hf.row(w,a.generation,i,0,&row,sizeof row));
        OK(hf.cell(w,a.generation,i,D6H_ORIGINAL,0,0,&raw,sizeof raw));
        OK(hf.cell(w,a.generation,i,D6H_BACKEND,0,0,&actual,sizeof actual));
        REQUIRE(raw.dimension==1 && sameCell(raw,actual));
        REQUIRE(row.joint==jid && row.local_row==0 && row.seed==raw.seed &&
                row.proposed==raw.solution && row.applied==raw.solution && std::isfinite(row.applied));
        if(e.phase)REQUIRE(row.seed==position);else position=row.applied;
        if(i>=count-2){
            OK(hist.cell(w,e.phase,D6H_ORIGINAL,0,0,&last,sizeof last));
            REQUIRE(sameCell(raw,last));
            REQUIRE(row.applied==(e.phase?result.diag[0].velocity_impulse:result.diag[0].position_impulse));
        }
        if(i==0){
            D6HCell bad{};bad.dimension=123;
            REQUIRE(hf.cell(w,a.generation,i,99,0,0,&bad,sizeof bad)==D6_INVALID && bad.dimension==123);
            REQUIRE(hf.cell(w,a.generation,i,0,1,0,&bad,sizeof bad)==D6_INVALID && bad.dimension==123);
            REQUIRE(hf.cell(w,a.generation,i,0,0,1,&bad,sizeof bad)==D6_INVALID && bad.dimension==123);
            row.local_row=-7;
            REQUIRE(hf.row(w,a.generation,i,1,&row,sizeof row)==D6_INVALID && row.local_row==-7);
        }
        ++read;
    }
    REQUIRE(read==(capture?a.stored:0));
    if(backend==D6H_MATRIX_PGS){
        REQUIRE(unmet>0 && met+unmet==a.stored);
        REQUIRE(threshold>0?met>0:met==0);
    }
    if(backend==D6H_NEWTON)REQUIRE(converged==a.stored);
    // A rejected request leaves the prior successful record readable.
    D6HFOutcome after{};
    step.dt=-dt;stats.completed=777;
    REQUIRE(scene.step(w,&step,sizeof step,&stats,sizeof stats)!=D6_OK && stats.completed==777);
    OK(hf.outcome(w,&after,sizeof after));
    REQUIRE(after.generation==a.generation && after.events==a.events && after.stats.total==a.stats.total);
    if(matrix){
        D6HFEvent old{};OK(hf.event(w,a.generation,0,&old,sizeof old));REQUIRE(old.substep==1);
    }
    D6Status foreign=D6_OK;
    std::thread t([&]{D6HFOutcome other{};foreign=hf.outcome(w,&other,sizeof other);});t.join();
    REQUIRE(foreign==D6X_STALE);
    // An admitted no-op has a new generation and no solver calls.
    step.dt=0;
    OK(scene.step(w,&step,sizeof step,&stats,sizeof stats));
    OK(hf.outcome(w,&after,sizeof after));
    REQUIRE(after.generation!=a.generation && !after.events && !after.stored && !after.dropped &&
            !after.stats.completed && !stats.completed && after.stats.total==a.stats.total);
    if(matrix){
        REQUIRE(hf.event(w,a.generation,0,&invalid,sizeof invalid)==D6X_STALE && invalid.substep==999);
        D6HFRow row{};D6HCell cell{};
        REQUIRE(hf.row(w,a.generation,0,0,&row,sizeof row)==D6X_STALE);
        REQUIRE(hf.cell(w,a.generation,0,0,0,0,&cell,sizeof cell)==D6X_STALE);
    }
    OK(scene.destroy(w));const H stale=w;w=0;
    REQUIRE(hf.outcome(stale,&after,sizeof after)==D6X_STALE);
    std::fprintf(out,"%u,%u,%u,%.9g,%d,%u,%u,%u,%u,%u,%u,%u,%.9g,%llu,%llu\n",
        backend,assembly,capture,threshold,n,a.events,a.stored,a.dropped,read,met,unmet,
        converged,vx,(unsigned long long)a.generation,(unsigned long long)after.generation);
    ++cases;
}
}
int main(int argc,char** argv)try{
    REQUIRE(argc==3);
    out=std::fopen(argv[2],"w");REQUIRE(out);
    std::fprintf(out,"backend,assembly,capture,threshold,substeps,events,stored,dropped,rows_read,met,unmet,newton_converged,vx,generation,zero_generation\n");
    OK(d6h_query(D6H_ABI_V2,sizeof api,&api));
    H module=0;
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_ORIGINAL,D6H_ABI_V2,sizeof scene,&scene));
    OK(api.extension(session,D6H_EXT_HISTORY,D6H_ABI_V2,sizeof hist,&hist));
    REQUIRE(api.extension(session,D6HF_EXT_FALLBACK,0,sizeof hf,&hf)==D6_ABI_MISMATCH);
    REQUIRE(api.extension(session,D6HF_EXT_FALLBACK,D6HF_ABI_V2,sizeof hf-1,&hf)==D6_BUFFER_SIZE);
    OK(api.extension(session,D6HF_EXT_FALLBACK,D6HF_ABI_V2,sizeof hf,&hf));
    REQUIRE(hf.version==D6HF_ABI_V2 && hf.size==sizeof hf && hf.outcome_bytes==sizeof(D6HFOutcome) &&
            hf.event_bytes==sizeof(D6HFEvent) && hf.row_bytes==sizeof(D6HFRow));
    for(unsigned capture=0;capture<=1;++capture){
        run(D6H_PGS,D6H_FAST,capture,0,3);
        for(unsigned assembly=0;assembly<=1;++assembly){
            run(D6H_MATRIX_PGS,assembly,capture,0,3);
            run(D6H_MATRIX_PGS,assembly,capture,1.e-5f,3);
            run(D6H_NEWTON,assembly,capture,0,3);
        }
    }
    run(D6H_MATRIX_PGS,D6H_FAST,1,0,260);
    REQUIRE(cases==15);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    REQUIRE(!std::ferror(out) && !std::fclose(out));
    std::puts("EDGE PASS worlds=15 capacity=520 stored=512 dropped=8");return 0;
}catch(const std::exception& e){std::fprintf(stderr,"edge %s\n",e.what());return 1;}
