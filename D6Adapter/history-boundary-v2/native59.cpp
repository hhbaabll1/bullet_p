// Native Bullet P2P has one MLCP stage. Its split-impulse pass skips
// joint rows by padding with a zero-impulse identity, not another D6 phase.
#include <d6hf/fallback.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace {
using H=D6XHandle;
D6XApiV2 api{};
D6XOriginalV2 scene{};
D6HApiV2 hist{};
D6HFApiV2 hf{};
H session{};
FILE* out=nullptr;
unsigned solver,assembly,split,cases,rows,calls,identity;
#define CHECK(x) do{ if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);throw std::runtime_error("check");} }while(0)
#define OK(x) do{auto code_=(x);if(code_!=D6_OK){std::fprintf(stderr,"line %d: %s status=%d\n",__LINE__,#x,int(code_));throw std::runtime_error("api");}}while(0)
struct Scope {
    H w=0;
    ~Scope(){if(w)scene.destroy(w);}
};
bool near(float a,float b){return std::fabs(a-b)<2e-5f;}
void run(){
    D6OWorld world{};D6OBody b{};D6OJoint j{};
    OK(scene.defaults(&world,sizeof world,&b,sizeof b,&j,sizeof j));
    world.flags=0;world.solver_mode=0;world.gravity={};world.cfm=0;
    world.split_impulse=split;world.iterations=64;
    D6HOptions opt{};opt.version=D6H_ABI_V2;opt.size=sizeof opt;
    opt.backend=solver;opt.assembly=assembly;opt.capture=1;
    Scope s;H& w=s.w;
    OK(hist.create(session,&world,sizeof world,&opt,sizeof opt,&w));
    b.id=1;b.mask=0;b.mass=2;b.flags=D6O_NEVER_SLEEP;b.gyro=0;
    b.linear_damping=0;b.linear={.75f,-.5f,.25f};
    OK(scene.add_body(w,&b,sizeof b));
    j.kind=D6O_NATIVE_P2P;j.id=UINT64_C(0x100000083);
    j.bodies[0]=b.id;j.bodies[1]=0;j.options=0;j.damping=1;j.clamp=0;
    j.pivot[0]={};j.pivot[1]={};
    OK(scene.add_joint(w,&j,sizeof j));
    D6OStep step{D6X_ABI_V2,sizeof step,1.f/128,1.f/128,0,0};D6OStats st{};
    OK(scene.step(w,&step,sizeof step,&st,sizeof st));
    CHECK(st.completed==1 && !st.position_phases && !st.velocity_phases);
    D6HFOutcome o{};OK(hf.outcome(w,&o,sizeof o));
    CHECK(o.completed_call && o.status==D6_OK && o.events==1 && o.stored==1 &&
          !o.dropped && !o.fallbacks && !o.failed_calls && !o.missing_matrices && !o.missing_rows);
    D6HFEvent e{};OK(hf.event(w,o.generation,0,&e,sizeof e));
    CHECK(e.generation==o.generation && e.backend==solver && e.assembly==assembly);
    CHECK(!e.bridge && !e.scaled && e.full_rows==3 && e.backend_rows==3 && !e.removed);
    CHECK(e.rows_valid && e.primary_ok && e.split==split && e.split_called==split);
    if(split)CHECK(e.split_ok);
    CHECK(e.calls==1+split && e.matrix_mask==(split?7u:3u));
    CHECK(e.accepted && !e.fallback && !e.failed && !e.rejected &&
          e.route==D6HF_MATRIX && e.reason==D6HF_ACCEPTED);
    D6OState state{};OK(scene.state(w,1,&state,sizeof state));
    CHECK(near(state.linear.x,0) && near(state.linear.y,0) && near(state.linear.z,0));
    const float velocity[]={b.linear.x,b.linear.y,b.linear.z};
    float impulse[3]{};
    unsigned checked=0;
    for(unsigned i=0;i<3;++i){
        D6HFRow r{};OK(hf.row(w,o.generation,0,i,&r,sizeof r));
        CHECK(r.joint==j.id && r.local_row==int(i) && !r.seed);
        CHECK(std::isfinite(r.applied) && std::fabs(r.applied)>0 && r.proposed==r.applied);
        CHECK(near(r.applied,-b.mass*velocity[i]));impulse[i]=r.applied;
        if(split)CHECK(!r.split_seed && !r.split_proposed && !r.split_applied);
        for(unsigned k=0;k<3;++k){
            D6HCell raw{},primary{},pad{};
            OK(hf.cell(w,o.generation,0,D6H_ORIGINAL,i,k,&raw,sizeof raw));
            OK(hf.cell(w,o.generation,0,D6H_BACKEND,i,k,&primary,sizeof primary));
            CHECK(raw.dimension==3 && primary.dimension==3 && raw.a==primary.a &&
                  raw.rhs==primary.rhs && raw.lower==primary.lower && raw.upper==primary.upper &&
                  raw.seed==primary.seed && raw.solution==primary.solution &&
                  raw.dependency==primary.dependency && primary.solution==r.applied && primary.seed==r.seed);
            CHECK(near(primary.a,i==k?.5f:0.f) && near(primary.rhs,-velocity[i]));
            pad.dimension=777;
            const auto rc=hf.cell(w,o.generation,0,D6HF_SPLIT,i,k,&pad,sizeof pad);
            if(!split)CHECK(rc==D6H_NO_CALL && pad.dimension==777);
            else{
                CHECK(rc==D6_OK && pad.dimension==3 && pad.a==(i==k?1.f:0.f));
                CHECK(!pad.rhs && !pad.lower && !pad.upper && !pad.seed && !pad.solution && pad.dependency==-1);
                CHECK(pad.seed==r.split_seed && pad.solution==r.split_proposed && pad.solution==r.split_applied);
                ++checked;
            }
        }
        ++rows;
    }
    CHECK(checked==9*split);
    std::fprintf(out,"%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
        solver,assembly,e.split,e.split_called,e.primary_ok,e.split_ok,e.bridge,e.calls,e.matrix_mask,
        e.full_rows,e.fallback,checked,impulse[0],impulse[1],impulse[2],state.linear.x,state.linear.y,state.linear.z);
    OK(scene.destroy(w));w=0;
    ++cases;calls+=e.calls;identity+=checked;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"backend,assembly,split,split_called,primary_ok,split_ok,bridge,calls,matrix_mask,rows,fallback,identity_cells,px,py,pz,vx,vy,vz\n");
    H module{};
    OK(d6h_query(D6H_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_ORIGINAL,D6H_ABI_V2,sizeof scene,&scene));
    OK(api.extension(session,D6H_EXT_HISTORY,D6H_ABI_V2,sizeof hist,&hist));
    OK(api.extension(session,D6HF_EXT_FALLBACK,D6HF_ABI_V2,sizeof hf,&hf));
    for(solver=1;solver<=2;++solver)for(assembly=0;assembly<2;++assembly)
        for(split=0;split<2;++split)run();
    CHECK(cases==8 && calls==12 && rows==24 && identity==36);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::puts("NATIVE59 PASS worlds=8 calls=12 rows=24 identity_cells=36");
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"native59 solver=%u assembly=%u split=%u case=%u %s\n",solver,assembly,split,cases,e.what());
    return 1;
}
