#include <d6h/history.h>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <stdexcept>

#define CHECK(x) do{if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);throw std::runtime_error("check");}}while(0)
#define OK(x) do{D6Status rc_=(x);if(rc_){std::fprintf(stderr,"line %d: %s rc=%d\n",__LINE__,#x,int(rc_));throw std::runtime_error("status");}}while(0)
namespace {
D6XApiV2 base{};
D6XOriginalV2 api{};
D6HApiV2 hist{};
using Handle=D6XHandle;
Handle session=0;
FILE* csv=nullptr;
unsigned cases=0;
struct Trial {
    Handle w=0;
    D6OWorld world{};
    D6OJoint joint{};
    D6OBody body{};
    D6HOptions opt{};
    Trial(unsigned solver,unsigned assembly,unsigned reduce,unsigned capture=1){
        OK(api.defaults(&world,sizeof world,&body,sizeof body,&joint,sizeof joint));
        opt.version=D6H_ABI_V2;opt.size=sizeof opt;opt.backend=solver;
        opt.assembly=assembly;opt.reduce=reduce;opt.capture=capture;
        world.position_iterations=world.velocity_iterations=64;
        OK(hist.create(session,&world,sizeof world,&opt,sizeof opt,&w));
        D6HTrace t{};
        CHECK(hist.trace(w,&t,sizeof t)==D6H_NO_CALL);
        body.id=1;body.mass=2;body.linear.x=0.75f;
        OK(api.add_body(w,&body,sizeof body));
        joint.id=11;joint.bodies[0]=1;joint.options=D6O_SNAPSHOT;
        joint.desc.axis[0].motion=D6_LIMITED;
        joint.desc.axis[0].lower=joint.desc.axis[0].upper=0;
    }
    void close(){
        OK(api.remove_joint(w,joint.id));OK(api.remove_body(w,1));OK(api.destroy(w));
        D6HTrace t{};CHECK(hist.trace(w,&t,sizeof t)==D6X_STALE);w=0;
    }
    ~Trial(){if(w)api.destroy(w);}
    D6OResult run(const char* label,bool compact,bool expectPair){
        D6OStep dt{D6X_ABI_V2,sizeof dt,1.f/128,1.f/128,0,0};
        D6OStats s{};
        if(auto rc=api.step(w,&dt,sizeof dt,&s,sizeof s)){
            char message[512]{};api.last_error(w,message,sizeof message);
            std::fprintf(stderr,"case=%s backend=%u asm=%u reduce=%u status=%d %s\n",
                         label,opt.backend,opt.assembly,opt.reduce,int(rc),message);CHECK(!rc);
        }
        CHECK(s.completed==1 && s.position_phases==1 && s.velocity_phases==1);
        D6HTrace t{};
        OK(hist.trace(w,&t,sizeof t));
        CHECK(t.backend==opt.backend && t.assembly==opt.assembly && !t.fallbacks &&
              !t.failed_reductions && !t.rejected_candidates && t.position_phases==1 && t.velocity_phases==1);
        D6OResult result{};OK(api.result(w,11,&result,sizeof result));
        CHECK(result.rows_valid && result.source_count==2 && result.count==2);
        D6OState b{};OK(api.state(w,1,&b,sizeof b));
        CHECK(std::isfinite(b.linear.x));
        if(expectPair)CHECK(std::abs(b.linear.x)<1e-5f);
        if(opt.backend){
            CHECK(t.fast==1-opt.assembly && t.multiply==opt.assembly);
            CHECK(t.reduced_solves==(compact?2u:0u) && t.pairs_removed==t.reduced_solves);
        }else CHECK(!t.fast && !t.multiply && !t.pairs_removed && !t.reduced_solves);
        for(unsigned k=0;k<2;++k){
            const auto& p=t.phase[k];
            D6HCell raw{},mat{},other{},cross{};
            if(opt.backend){
                CHECK(p.calls==1 && !p.failed && p.valid && p.full_rows==2 && p.backend_rows==unsigned(compact?1:2));
                if(opt.backend==D6H_NEWTON)CHECK(p.newton_status==3);
                if(opt.capture){
                    OK(hist.cell(w,k,D6H_ORIGINAL,0,0,&raw,sizeof raw));
                    OK(hist.cell(w,k,D6H_ORIGINAL,1,1,&other,sizeof other));
                    OK(hist.cell(w,k,D6H_ORIGINAL,0,1,&cross,sizeof cross));
                    OK(hist.cell(w,k,D6H_BACKEND,0,0,&mat,sizeof mat));
                    CHECK(raw.dimension==2 && mat.dimension==p.backend_rows && mat.a==raw.a);
                    CHECK(hist.cell(w,k,D6H_BACKEND,p.backend_rows,0,&mat,sizeof mat)==D6_INVALID);
                    if(compact){
                        CHECK(other.a==raw.a && cross.a==-raw.a && other.rhs==-raw.rhs);
                        CHECK(mat.lower<0 && raw.lower==0 && other.lower==0);
                        CHECK(std::abs(mat.solution-(raw.solution-other.solution))<1e-6f);
                    }
                }
            }else CHECK(!p.calls && !p.valid);
            if(!opt.backend || !opt.capture)CHECK(hist.cell(w,k,0,0,0,&raw,sizeof raw)==D6H_NO_CALL);
            std::fprintf(csv,"%s,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
                 label,opt.backend,opt.assembly,opt.reduce,k,result.source_count,result.count,t.fast,t.multiply,
                 p.calls,p.full_rows,p.backend_rows,t.fallbacks,raw.a,raw.rhs,mat.seed,mat.solution,b.linear.x,p.newton_residual);
        }
        ++cases;
        return result;
    }
};
void route(unsigned backend,unsigned assembly){
    D6OResult cold{};
    for(unsigned reduce:{0u,1u}){
        Trial trial(backend,assembly,reduce);
        auto& j=trial.joint;
        OK(api.add_joint(trial.w,&j,sizeof j));
        auto result=trial.run("hard",backend && reduce,true);
        if(!reduce)cold=result;
        else{
            CHECK(!std::memcmp(cold.source,result.source,2*sizeof(D6RowV1)));
            if(!backend){
                CHECK(cold.snapshot_valid && result.snapshot_valid);
                CHECK(!std::memcmp(cold.source_position,result.source_position,2*sizeof(float)));
                CHECK(!std::memcmp(cold.source_velocity,result.source_velocity,2*sizeof(float)));
            }
        }
        j.desc.preprocessing=D6_PRE_ORTHOGONAL;
        j.desc.allow_pair_reduction=0;
        OK(api.update(trial.w,&j,sizeof j));trial.run("orthogonal_off",false,true);
        j.desc.allow_pair_reduction=1;
        OK(api.update(trial.w,&j,sizeof j));trial.run("orthogonal_on",backend && reduce,true);
        j.desc.preprocessing=D6_PRE_IMPROVED_SLERP;
        OK(api.update(trial.w,&j,sizeof j));trial.run("improved",backend && reduce,true);
        j.desc.axis[0].upper=.1f;j.desc.axis[0].lower=-.1f;
        OK(api.update(trial.w,&j,sizeof j));trial.run("finite_width",false,false);
        j.desc.axis[0].lower=j.desc.axis[0].upper=0;
        j.desc.axis[0].limit.restitution=.4f;
        CHECK(api.update(trial.w,&j,sizeof j)==D6_INVALID);
        j.desc.axis[0].lower=-.1f;j.desc.axis[0].upper=.1f;
        OK(api.update(trial.w,&j,sizeof j));trial.run("bounce",false,false);
        if(backend){
            trial.world.flags=D6O_RESTART;
            CHECK(api.configure(trial.w,&trial.world,sizeof trial.world)==D6_INVALID);
        }
        trial.close();
    }
    Trial plain(backend,assembly,1,0);
    OK(api.add_joint(plain.w,&plain.joint,sizeof plain.joint));
    plain.run("without_capture",backend!=0,true);
    plain.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);
    csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"case,backend,assembly,reduce,phase,source,prepared,fast,multiply,calls,full,actual,fallbacks,A00,rhs,backend_seed,backend_solution,vx,residual\n");
    CHECK(d6h_query(99,sizeof base,&base)==D6_ABI_MISMATCH);
    OK(d6h_query(D6H_ABI_V2,sizeof base,&base));
    Handle module=0;
    OK(base.open(argv[1],std::strlen(argv[1]),&module));OK(base.acquire(module,D6X_ADVANCED,&session));
    OK(base.extension(session,D6X_EXT_ORIGINAL,D6H_ABI_V2,sizeof api,&api));
    OK(base.extension(session,D6H_EXT_HISTORY,D6H_ABI_V2,sizeof hist,&hist));
    CHECK(hist.options_bytes==sizeof(D6HOptions) && hist.trace_bytes==sizeof(D6HTrace) && hist.cell_bytes==sizeof(D6HCell));
    for(unsigned b=0;b<=2;++b)for(unsigned a=0;a<=(b?1u:0u);++a)route(b,a);
    CHECK(cases==65);
    OK(base.release(session));OK(base.close(module));OK(base.can_unload());
    CHECK(!std::ferror(csv) && !std::fclose(csv));
    std::printf("HISTORY USER PASS steps=%u phases=%u\n",cases,cases*2);
    return 0;
}catch(...){return 1;}
