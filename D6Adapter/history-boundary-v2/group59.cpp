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
// Enough independent D6s to trigger multiple real Bullet batches and
// exhaust the per-step matrix budget before the record limit.
float probe(unsigned capture){
    D6OWorld world{};D6OBody body{};D6OJoint j{};
    OK(scene.defaults(&world,sizeof world,&body,sizeof body,&j,sizeof j));
    world.solver_mode=world.flags=0;world.gravity={};
    world.position_iterations=world.velocity_iterations=2;
    D6HOptions opt{};opt.size=sizeof opt;opt.version=D6H_ABI_V2;
    opt.backend=D6H_MATRIX_PGS;opt.capture=capture;
    Close c;
    OK(hist.create(session,&world,sizeof world,&opt,sizeof opt,&c.w));
    body.mass=2;body.mask=0;body.flags=D6O_NEVER_SLEEP;body.gyro=0;
    j.desc.limits_are_forces=1;j.desc.axis[0].motion=D6_FREE;
    j.desc.axis[0].drive={0,128,8,0,1};j.desc.axis[0].target_velocity=24;
    constexpr int count=133,steps=40;
    for(int i=1;i<=count;++i){
        body.id=i;j.bodies[1]=i;j.id=jid+i;
        OK(scene.add_body(c.w,&body,sizeof body));OK(scene.add_joint(c.w,&j,sizeof j));
    }
    D6OStep tick{D6X_ABI_V2,sizeof tick,dt*steps,dt,steps,0};D6OStats st{};
    OK(scene.step(c.w,&tick,sizeof tick,&st,sizeof st));
    D6HFOutcome a{};OK(hf.outcome(c.w,&a,sizeof a));
    std::printf("capture=%u events=%u missing=%u dropped=%u\n",capture,a.events,a.missing_matrices,a.dropped);
    REQUIRE(st.completed==steps && !a.dropped && !a.missing_rows && !a.fallbacks);
    REQUIRE(a.events>steps*2 && a.events==a.stored && (a.missing_matrices>0)==bool(capture));
    unsigned budget=D6HF_CELL_LIMIT,miss=0,rows=0,last=0,group=0;
    for(index59=0;index59<a.stored;++index59){
        D6HFEvent e{};OK(hf.event(c.w,a.generation,index59,&e,sizeof e));
        REQUIRE(e.phase==index59%2 && e.accepted && e.bridge && e.rows_valid==capture && !e.split);
        if(e.substep!=last){REQUIRE(e.substep==last+1 && !e.phase);last=e.substep;group=0;}
        if(!e.phase)++group;
        REQUIRE(e.group==group);rows+=e.full_rows;
        for(unsigned k=0;k<2;++k){
            const unsigned cells=e.full_rows*e.full_rows;
            bool got=capture && budget>=cells;
            if(got)budget-=cells;else if(capture)++miss;
            REQUIRE(bool(e.matrix_mask&(1u<<k))==got);
            D6HCell cell{};auto rc=hf.cell(c.w,a.generation,index59,k,0,0,&cell,sizeof cell);
            REQUIRE(rc==(got?int(D6_OK):int(D6H_NO_CALL)));
        }
        std::fprintf(out,"%u,%u,%u,%u,%u,%u,%u,%u\n",capture,index59,e.substep,e.group,e.phase,e.full_rows,e.matrix_mask,miss);
    }
    REQUIRE(rows==count*steps*2 && miss==a.missing_matrices);
    D6OState s{};OK(scene.state(c.w,count,&s,sizeof s));
    REQUIRE(s.linear.x!=0 && std::isfinite(s.linear.x));return s.linear.x;
}
}
int main(int argc,char** argv)try{
    REQUIRE(argc==3);
    out=std::fopen(argv[2],"w");REQUIRE(out);
    std::fprintf(out,"capture,event,substep,group,phase,rows,mask,misses\n");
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
    float control=probe(0);REQUIRE(probe(1)==control);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    REQUIRE(!std::ferror(out) && !std::fclose(out));
    std::puts("GROUP PASS worlds=2");return 0;
}catch(const std::exception& e){std::fprintf(stderr,"edge %s\n",e.what());return 1;}
