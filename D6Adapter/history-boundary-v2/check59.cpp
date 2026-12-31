// Exercise only installed D6O, D6H and D6HF interfaces. The 20-row world
// matches the original DomainBridgeTest and D6H reproduce.cpp fixtures.
#include <d6hf/fallback.h>
#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

namespace {
#define CHECK59(x) do { if(!(x))throw std::runtime_error("line "+std::to_string(__LINE__)+" " #x); }while(0)
#define OK59(x) do { auto rc59=(x); if(rc59!=D6_OK)throw std::runtime_error("line "+std::to_string(__LINE__)+" " #x " status "+std::to_string(rc59)); }while(0)
D6XApiV2 api{};
D6XOriginalV2 scene{};
D6HApiV2 h{};
D6HFApiV2 hf{};
D6XHandle module=0,session=0;
FILE* out=nullptr;
unsigned assembly=0,reduce=0,scaled=0,which=0,serial=0,rows=0;
bool simd=false;
constexpr float dt=1.f/60;
using State=std::array<D6OState,2>;
const char* scenario="begin";

struct World {
    D6XHandle w=0;
    explicit World(bool direct=false){
        D6OWorld cfg{};D6OBody body{};D6OJoint joint{};
        OK59(scene.defaults(&cfg,sizeof cfg,&body,sizeof body,&joint,sizeof joint));
        cfg.position_iterations=cfg.velocity_iterations=100;
        D6HOptions opt{};opt.version=D6H_ABI_V2;opt.size=sizeof opt;
        if(!direct){
            opt.backend=D6H_NEWTON;opt.assembly=assembly;opt.reduce=reduce;opt.capture=1;
            opt.custom_newton=1;opt.line_search_iterations=20;opt.atol=1e-6f;
            opt.armijo=1e-4f;opt.pivot_tolerance=scaled?.999f:32*FLT_EPSILON;
            opt.residual_tolerance=64*FLT_EPSILON;
        }
        OK59(h.create(session,&cfg,sizeof cfg,&opt,sizeof opt,&w));
        body.shape=D6O_BOX;body.dimensions={.1f,.1f,.1f};body.id=1;
        body.mass=3;body.inertia={1,2,3};body.group=0;
        OK59(scene.add_body(w,&body,sizeof body));
        body.id=2;body.mass=2;body.inertia={2,3,4};
        body.pose.p={.01f,.02f,-.01f};
        body.pose.q={std::sin(.015f),0,0,std::cos(.015f)};
        OK59(scene.add_body(w,&body,sizeof body));
        joint.id=12;joint.bodies[0]=1;joint.bodies[1]=2;joint.disable_collision=1;
        auto& p=joint.desc;
        if(scaled)p.mass_scale.linear1=.5f;
        p.angular_limited=7;p.pyramid_enabled=1;p.angular_config=D6_SLERP;p.distance_enabled=1;
        p.twist=p.swing=p.swing1=p.swing2=p.slerp={25,3,1,0,1};
        for(auto& a:p.axis){a.motion=D6_LIMITED;a.lower=a.upper=0;a.drive.stiffness=25;a.drive.damping=3;}
        OK59(scene.add_joint(w,&joint,sizeof joint));
    }
    World(const World&)=delete;
    ~World(){if(w && scene.destroy(w)!=D6_OK)std::terminate();}
    State bodies() const {
        State s{};
        for(unsigned i=0;i<2;++i){
            OK59(scene.state(w,i+1,&s[i],sizeof s[i]));
            CHECK59(s[i].id==i+1 && s[i].inverse_mass==1.f/float(3-i));
        }
        return s;
    }
    D6HFOutcome outcome() const {
        D6HFOutcome o{};OK59(hf.outcome(w,&o,sizeof o));return o;
    }
    D6HFEvent event(uint64_t gen,unsigned e)const{
        D6HFEvent v{};OK59(hf.event(w,gen,e,&v,sizeof v));return v;
    }
    D6Status step(float time,int steps,D6OStats& s){
        D6OStep req{D6H_ABI_V2,sizeof req,time,dt,steps,0};
        return scene.step(w,&req,sizeof req,&s,sizeof s);
    }
};

float compare(const State& a,const State& b){
    float err=0;
    auto add=[&](float x,float y){
        CHECK59(std::isfinite(x)&&std::isfinite(y));err=std::max(err,std::abs(x-y));
    };
    auto vec=[&](D6Vec3 x,D6Vec3 y){add(x.x,y.x);add(x.y,y.y);add(x.z,y.z);};
    for(int i=0;i<2;++i){
        const auto& x=a[i]; const auto& y=b[i];
        vec(x.pose.p,y.pose.p);vec(x.linear,y.linear);vec(x.angular,y.angular);
        add(x.pose.q.x,y.pose.q.x);add(x.pose.q.y,y.pose.q.y);
        add(x.pose.q.z,y.pose.q.z);add(x.pose.q.w,y.pose.q.w);
    }
    return err;
}
D6HFOutcome run(World& w,unsigned count,uint64_t prior){
    D6OStats s;std::memset(&s,0xa5,sizeof s);D6OStats old=s;
    D6Status rc=w.step(count*dt,count==1?0:int(count),s);
    auto v=w.outcome();
    CHECK59(v.completed_call==1 && v.status==rc && v.backend==D6H_NEWTON && v.assembly==assembly);
    CHECK59(v.stats.completed==count && v.stats.total==prior+count && v.stats.requested==int(count));
    CHECK59(v.stats.position_phases==count && v.stats.velocity_phases==count);
    CHECK59(v.events==2*count && v.stored==v.events && !v.dropped && !v.missing_rows && !v.missing_matrices);
    CHECK59(v.failed_calls==v.fallbacks && !v.rejected_candidates && v.capture);
    CHECK59(v.scaled_fallbacks==v.fallbacks*scaled);
    CHECK59(rc==(v.fallbacks?D6Status(D6H_FALLBACK):D6Status(D6_OK)));
    if(v.fallbacks){
        CHECK59(!std::memcmp(&old,&s,sizeof s));
        D6OResult j{};OK59(scene.result(w.w,12,&j,sizeof j));CHECK59(!j.rows_valid);
        for(const auto& actor:w.bodies())CHECK59(!actor.motion_valid);
    }else CHECK59(s.total==v.stats.total && s.completed==v.stats.completed);
    return v;
}
void inspect(World& w,const D6HFOutcome& o,bool initial,float stateError){
    D6HTrace trace{};OK59(h.trace(w.w,&trace,sizeof trace));
    CHECK59(trace.fallbacks==o.fallbacks && trace.backend==o.backend && trace.assembly==o.assembly);
    unsigned falls=0,removed=0;
    float position[20]{};
    unsigned group=0,dim=0;
    for(which=0;which<o.events;++which){
        auto v=w.event(o.generation,which);
        unsigned phase=which%2;
        CHECK59(v.generation==o.generation && v.substep==which/2+1 && v.group>=1 && v.phase==phase);
        CHECK59(v.backend==o.backend && v.assembly==assembly && v.scaled==scaled && v.bridge);
        CHECK59(v.calls==1 && v.budget==100 && v.rows_valid && v.matrix_mask==3);
        CHECK59(v.full_rows<=20 && v.full_rows>=v.backend_rows && v.backend_rows);
        CHECK59(v.removed==v.full_rows-v.backend_rows && !v.rejected);
        CHECK59(v.failed==v.fallback && v.accepted==!v.fallback && v.residual_valid);
        CHECK59(v.route==uint32_t(v.fallback?(scaled?D6HF_SCALED_SI:D6HF_SI):D6HF_MATRIX));
        CHECK59(v.reason==uint32_t(v.fallback?D6HF_BACKEND_FAILED:D6HF_ACCEPTED));
        CHECK59(v.fallback?v.newton_status!=3:v.newton_status==3);
        CHECK59(std::isfinite(v.initial_residual) && std::isfinite(v.residual));
        if(v.accepted)CHECK59(v.residual<=v.threshold);
        if(!phase){group=v.group;dim=v.full_rows;}else CHECK59(group==v.group && dim==v.full_rows);
        if(initial){
            CHECK59(v.full_rows==20);
            if(!scaled){
                CHECK59(v.backend_rows==(reduce && !phase?17u:20u));
                if(!reduce){
                    CHECK59(v.fallback==unsigned(!phase || simd));
                    CHECK59(v.newton_status==(v.fallback?8:3));
                }
            }
        }
        const bool latest=which+2>=o.events;
        if(latest){
            const auto& p=trace.phase[phase];
            CHECK59(p.newton_status==v.newton_status && p.newton_iterations==v.iterations);
            CHECK59(p.backend_rows==v.backend_rows && p.full_rows==v.full_rows && p.valid==v.accepted);
            CHECK59(p.newton_residual==v.residual && p.initial_residual==v.initial_residual && p.threshold==v.threshold);
        }
        falls+=v.fallback;removed+=v.removed;
        unsigned cells=0,carry=0,changed=0;
        for(unsigned space=0;space<2;++space){
            const unsigned n=space?v.backend_rows:v.full_rows;
            for(unsigned i=0;i<n;++i){
                D6HFRow row{};
                if(space==D6H_ORIGINAL){
                    OK59(hf.row(w.w,o.generation,which,i,&row,sizeof row));
                    CHECK59(row.joint==12 && row.local_row==int(i));
                    CHECK59(std::isfinite(row.seed) && std::isfinite(row.proposed) && std::isfinite(row.applied));
                    if(v.fallback)CHECK59(row.proposed==row.seed);
                    else CHECK59(row.proposed==row.applied);
                    if(!phase){CHECK59(row.seed==0);position[i]=row.applied;}
                    else{CHECK59(row.seed==position[i]);carry+=row.seed!=0;}
                    changed+=row.applied!=row.seed;
                }
                // Check both full matrices on the frozen case, then every
                // diagonal on each later event (including non-final stages).
                for(unsigned j=0;j<n;++j){
                    if(!initial && i!=j)continue;
                    D6HCell cell{};
                    OK59(hf.cell(w.w,o.generation,which,space,i,j,&cell,sizeof cell));++cells;
                    CHECK59(cell.dimension==n && std::isfinite(cell.a) && std::isfinite(cell.rhs));
                    if(space==D6H_ORIGINAL){
                        CHECK59(cell.seed==row.seed && cell.solution==row.proposed);
                        CHECK59(row.applied>=cell.lower && row.applied<=cell.upper);
                    }
                    if(latest){
                        D6HCell old{};OK59(h.cell(w.w,phase,space,i,j,&old,sizeof old));
                        CHECK59(!std::memcmp(&old,&cell,sizeof old));
                    }
                }
            }
        }
        if(initial)CHECK59(phase?carry>0:changed>0);
        std::fprintf(out,"%s,%s,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%d,%.9g,%.9g,%.9g,%u,%u,%u,%u,%llu,%llu,%u,%.9g\n",
            simd?"simd":"scalar",scenario,assembly,reduce,scaled,serial,which,v.substep,v.group,v.phase,
            v.full_rows,v.backend_rows,v.removed,v.route,v.fallback,v.newton_status,v.linear_status,v.iterations,
            double(v.initial_residual),double(v.residual),double(v.threshold),cells,carry,changed,unsigned(o.status),
            (unsigned long long)o.stats.completed,(unsigned long long)o.stats.total,o.fallbacks,double(stateError));
        ++rows;
    }
    CHECK59(falls==o.fallbacks && removed==trace.pairs_removed);
}

void runScenario(){
    scenario="twenty";serial=1;
    World subject,base(true);
    auto before=subject.bodies();
    const auto first=run(subject,1,0);
    CHECK59(first.fallbacks && first.status==D6H_FALLBACK);
    if(!scaled && !reduce)CHECK59(first.fallbacks==(simd?2u:1u));
    D6OStats pgs{};OK59(base.step(dt,0,pgs));CHECK59(pgs.completed==1);
    auto after=subject.bodies();
    CHECK59(compare(before,after)>1e-4f);
    const float error=compare(after,base.bodies());
    // Compare with the direct PGS baseline in the original uncompressed case.
    // Alternative reduced policies may produce different valid row totals.
    if(!reduce && (!scaled || first.fallbacks==2))CHECK59(error<=2e-5f);
    inspect(subject,first,true,error);
    scenario="reject";
    auto ev=subject.event(first.generation,0);
    D6OStats invalid{};invalid.total=991;
    CHECK59(subject.step(-dt,0,invalid)!=D6_OK && invalid.total==991);
    const auto held=subject.outcome();
    CHECK59(held.generation==first.generation && held.stats.total==first.stats.total);
    const auto prior=subject.event(first.generation,0);
    CHECK59(ev.route==prior.route && ev.newton_status==prior.newton_status && ev.residual==prior.residual);
    CHECK59(compare(after,subject.bodies())==0);
    scenario="zero";
    const auto empty=run(subject,0,1);
    CHECK59(empty.generation>first.generation && !empty.events && !empty.fallbacks);
    D6HTrace t{};OK59(h.trace(subject.w,&t,sizeof t));
    CHECK59(!t.fallbacks && !t.phase[0].calls && !t.phase[1].calls);
    D6HFEvent old{};old.substep=503;
    CHECK59(hf.event(subject.w,first.generation,0,&old,sizeof old)!=D6_OK && old.substep==503);
    CHECK59(hf.event(subject.w,empty.generation,0,&old,sizeof old)!=D6_OK && old.substep==503);
    D6HCell unavailable{};unavailable.dimension=222;
    CHECK59(h.cell(subject.w,0,0,0,0,&unavailable,sizeof unavailable)==D6H_NO_CALL && unavailable.dimension==222);
    CHECK59(compare(after,subject.bodies())==0);
    // Independent public calls with the same fixed dt must reach the same
    // physics state. Fallback is already part of the completed public call.
    World control;
    const auto ref=run(control,1,0);
    CHECK59(ref.fallbacks==first.fallbacks && compare(after,control.bodies())==0);
    uint64_t previous=empty.generation;
    for(serial=2;serial<=3;++serial){
        scenario="multi";
        const unsigned start=1+3*(serial-2);
        const auto multi=run(subject,3,start);
        CHECK59(multi.generation>previous);previous=multi.generation;
        unsigned expected=0;
        for(unsigned k=0;k<3;++k){
            const auto one=run(control,1,start+k);expected+=one.fallbacks;
            for(unsigned phase=0;phase<2;++phase){
                const auto a=subject.event(multi.generation,k*2+phase);
                const auto b=control.event(one.generation,phase);
                CHECK59(a.route==b.route && a.newton_status==b.newton_status &&
                        a.iterations==b.iterations && a.residual==b.residual);
            }
        }
        CHECK59(expected==multi.fallbacks);
        const float e=compare(subject.bodies(),control.bodies());
        CHECK59(e==0);
        inspect(subject,multi,false,e);
    }
}
}
int main(int argc,char** argv)try{
    CHECK59(argc==4);
    simd=!std::strcmp(argv[3],"simd");CHECK59(simd || !std::strcmp(argv[3],"scalar"));
    out=std::fopen(argv[2],"w");CHECK59(out);
    std::fprintf(out,"profile,scenario,assembly,reduce,scaled,serial,event,substep,group,phase,full,backend_rows,removed,route,fallback,newton,linear,iterations,initial,residual,threshold,cells,carried,changed,status,completed,total,fallbacks,state_diff\n");
    OK59(d6h_query(D6H_ABI_V2,sizeof api,&api));
    OK59(api.open(argv[1],std::strlen(argv[1]),&module));OK59(api.acquire(module,0,&session));
    OK59(api.extension(session,D6X_EXT_ORIGINAL,D6H_ABI_V2,sizeof scene,&scene));
    OK59(api.extension(session,D6H_EXT_HISTORY,D6H_ABI_V2,sizeof h,&h));
    OK59(api.extension(session,D6HF_EXT_FALLBACK,D6HF_ABI_V2,sizeof hf,&hf));
    CHECK59(hf.outcome_bytes==sizeof(D6HFOutcome) && hf.event_bytes==sizeof(D6HFEvent) && hf.row_bytes==sizeof(D6HFRow));
    for(assembly=0;assembly<2;++assembly)for(reduce=0;reduce<2;++reduce)for(scaled=0;scaled<2;++scaled)runScenario();
    CHECK59(rows==112);
    OK59(api.release(session));OK59(api.close(module));OK59(api.can_unload());
    CHECK59(!std::ferror(out) && !std::fclose(out));
    std::printf("HISTORY20 PASS worlds=8 events=%u preflight=8 zero=8 multi=16\n",rows);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"HISTORY20 scenario=%s assembly=%u reduce=%u scaled=%u serial=%u event=%u rows=%u %s\n",
        scenario,assembly,reduce,scaled,serial,which,rows,e.what());return 1;
}
