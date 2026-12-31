// Public client. The old-worker mode uses precisely the same D6X calls.
#include <d6oc/cache.h>
#include <d6u/parameters.h>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <algorithm>
namespace {
D6XApiV2 api{};
D6XOriginalV2 o{};
D6OCCacheV2 c{};
D6UParametersV2 params{};
D6XHandle module=0,session=0;
bool old=false;
FILE* logFile;
const char* action="init";
constexpr float h=.03125f;
constexpr auto all=D6O_CACHE|D6O_FEEDBACK|D6O_SNAPSHOT;
constexpr auto warm=D6O_WARM|D6O_RESTART|D6O_STORED;
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) do{int rc_=(x);if(rc_)throw std::runtime_error(std::string(#x)+" status "+std::to_string(rc_)+" line "+std::to_string(__LINE__));}while(0)
struct World {
    D6XHandle w=0;
    D6OBody b{};
    D6OJoint j{};
    D6OWorld cfg{};
    D6OStats stats{};
    D6OState state{};
    D6OResult r{};
    D6OCHistoryV2 a{};
    explicit World(unsigned flags=warm,unsigned options=all,bool scaled=false,bool empty=false){
        OK(o.defaults(&cfg,sizeof cfg,&b,sizeof b,&j,sizeof j));
        cfg.flags=flags;cfg.gravity={};cfg.solver_mode=0;
        cfg.position_iterations=4;cfg.velocity_iterations=3;cfg.iterations=7;
        OK(o.create(session,&cfg,sizeof cfg,&w));
        b.id=1;b.mask=0;b.flags=D6O_NEVER_SLEEP;b.gyro=0;
        OK(o.add_body(w,&b,sizeof b));
        j.id=11;j.bodies[1]=b.id;j.options=options;
        if(!empty){
            j.desc.axis[0].motion=D6_LOCKED;
            j.desc.axis[1].motion=D6_LOCKED;
        }
        if(scaled)j.desc.mass_scale.linear1=.5f;
        OK(o.add_joint(w,&j,sizeof j));
    }
    World(const World&)=delete;
    ~World(){if(w && o.destroy(w))std::terminate();}
    void config(){OK(o.configure(w,&cfg,sizeof cfg));}
    void update(){OK(o.update(w,&j,sizeof j));}
    void control(unsigned x){OK(o.control(w,11,x,nullptr,0));}
    void change(unsigned what,float x=8){
        D6OChange q{};q.version=D6X_ABI_V2;q.size=sizeof q;q.id=j.bodies[1];
        q.action=what;q.linear={x,0,0};q.mass=x;q.inertia={1,2,4};q.pose=b.pose;q.pose.p.x=x;
        OK(o.change(w,&q,sizeof q));
    }
    void read(const char* label,int status=0){
        action=label;
        OK(o.result(w,11,&r,sizeof r));
        OK(o.state(w,j.bodies[1],&state,sizeof state));
        if(!old){
            OK(c.read(w,11,&a,sizeof a));
            CHECK(a.version==D6X_ABI_V2 && a.size==sizeof a && a.id==11 && a.revision==r.revision);
            CHECK(a.world_flags==cfg.flags && a.joint_options==j.options);
            CHECK(a.rows_valid==r.rows_valid && a.cache_valid==r.cache_valid && a.snapshot_valid==r.snapshot_valid);
            CHECK(a.applied[0]==r.position_seed_rows && a.applied[1]==r.velocity_seed_rows);
            CHECK(a.cache_substep==r.cache_substep && a.snapshot_substep==r.snapshot_substep);
            if(a.cache_valid){
                CHECK(a.admission==r.admission && a.capture==r.capture && a.had_history==r.had_history);
                CHECK(a.candidate.count==r.candidate.count);
                if(a.admission!=D6_REUSE_READY)CHECK(!a.candidate.count && !(a.applied[0]|a.applied[1]));
                for(unsigned i=0;i<a.candidate.count;++i)for(unsigned k=0;k<2;++k){
                    float v=k?a.candidate.velocity[i]:a.candidate.position[i];
                    CHECK(v==(k?r.candidate.velocity[i]:r.candidate.position[i]));
                    CHECK(bool(a.nonzero[k]&(1u<<i))==bool(v!=0 && (a.applied[k]&(1u<<i))));
                }
            }
            if(a.snapshot_valid){
                CHECK(a.dt==r.snapshot_dt && a.revision==r.snapshot_revision);
                if(a.rows_valid)CHECK(a.source_count==r.source_count && a.prepared_count==r.count);
                for(unsigned i=0;i<a.source_count;++i){
                    CHECK(a.source[i].position==r.source_position[i] && a.source[i].velocity==r.source_velocity[i]);
                    if(!a.rows_valid)continue;
                    CHECK(a.source[i].axis==r.source[i].axis && a.source[i].kind==r.source[i].kind);
                    CHECK(!std::memcmp(&a.source[i].linear0,&r.source[i].linear0,sizeof(D6Vec3)));
                    double p=0,v=0;
                    for(unsigned k=0;k<r.count;++k){
                        p+=double(r.weights[k][i])*r.diag[k].position_impulse;
                        v+=double(r.weights[k][i])*r.diag[k].velocity_impulse;
                    }
                    CHECK(std::abs(p-r.source_position[i])<1e-6 && std::abs(v-r.source_velocity[i])<1e-6);
                }
            }
        }
        std::fprintf(logFile,"%s,%d,%u,%u,%llu,%llu,%u,%u,%u,%u,%u,%u,%d,%d,%u,%u,%u,%u,%u,%u,%u\n",
            label,status,cfg.flags,j.options,(unsigned long long)r.revision,(unsigned long long)r.cache_substep,
            r.rows_valid,state.motion_valid,r.snapshot_valid,r.cache_valid,r.feedback_valid,r.had_history,
            r.cache_valid?r.admission:-1,r.cache_valid?r.capture:-1,r.source_count,r.count,
            r.position_seed_rows,r.velocity_seed_rows,a.nonzero[0],a.nonzero[1],r.broken);
        std::fflush(logFile);
    }
    int go(float dt=h,int n=0,float fixed=h){
        D6OStep t{D6X_ABI_V2,sizeof t,dt,fixed,n,0};
        return o.step(w,&t,sizeof t,&stats,sizeof stats);
    }
    void run(const char* name,int expect=D6_REUSE_READY,float dt=h){
        action=name;change(D6O_FORCE);OK(go(dt));read(name);
        CHECK(stats.completed==1 && state.motion_valid && r.rows_valid);
        CHECK(bool(r.snapshot_valid)==bool(j.options&D6O_SNAPSHOT));
        CHECK(bool(r.cache_valid)==bool(j.options&D6O_CACHE));
        CHECK(bool(r.feedback_valid)==bool(j.options&D6O_FEEDBACK));
        if(r.cache_valid){
            CHECK(r.cache_substep==stats.total && r.capture==D6_REUSE_READY && r.admission==expect);
            unsigned mask=(cfg.flags&D6O_WARM)&&expect==D6_REUSE_READY?(1u<<r.count)-1:0;
            CHECK(r.position_seed_rows==mask && r.velocity_seed_rows==((cfg.flags&D6O_RESTART)?mask:0));
        }
    }
    void recover(const char* name){run(name,D6_REUSE_NO_HISTORY);run("warm_again");}
};
void zero(){
    World x;
    x.recover("first");
    const auto committed=x.r;const auto saved=x.state;
    for(int i=0;i<2;++i){
        OK(x.go(i?h*.5f:0,2));CHECK(!x.stats.completed);
        x.read(i?"half_step":"zero_step");
        CHECK(x.r.snapshot_valid && x.r.cache_valid && x.r.cache_substep==2);
        if(old)CHECK(!x.r.rows_valid && !x.state.motion_valid);
        else{
            CHECK(x.r.rows_valid && x.state.motion_valid && x.state.motion_substep==2);
            CHECK(!std::memcmp(&x.r,&committed,sizeof committed));
            CHECK(!std::memcmp(&saved.position_linear,&x.state.position_linear,sizeof(D6Vec3)));
        }
    }
    OK(x.go(h*.5f,2));x.read("finish_half");
    CHECK(x.stats.completed==1 && x.r.cache_substep==3 && x.r.admission==D6_REUSE_READY);
    x.control(D6O_ENABLE);x.read("enable_again");
    CHECK(x.r.rows_valid==unsigned(!old) && x.r.cache_valid);
    if(!old){
        OK(x.go(h*3,2));x.read("clamp_substeps");
        CHECK(x.stats.requested==3 && x.stats.completed==2 && x.r.cache_substep==5 && x.r.position_seed_rows==3);
    }
}
void lifecycle(){
    World x;
    x.read("before");CHECK(!x.r.snapshot_valid && !x.r.cache_valid && !x.r.rows_valid);
    x.recover("first");CHECK(x.a.applied[0]==3 && x.a.nonzero[0]==1);
    const auto previous=x.a;
    x.update();x.read("same_update");CHECK(!std::memcmp(&previous,&x.a,sizeof previous));
    auto bad=x.j;bad.desc.axis[0].lower=2;bad.desc.axis[0].upper=-1;
    CHECK(o.update(x.w,&bad,sizeof bad)!=D6_OK);x.read("invalid_update");
    CHECK(!std::memcmp(&previous,&x.a,sizeof previous));
    bad=x.j;bad.bodies[1]=55;CHECK(o.update(x.w,&bad,sizeof bad)==D6_INVALID);
    x.read("invalid_rebind");CHECK(x.r.position_seed_rows==3);
    D6OCHistoryV2 guard=previous;
    CHECK(c.read(x.w,11,&guard,sizeof guard-1)==D6_BUFFER_SIZE);
    CHECK(c.read(x.w,33,&guard,sizeof guard)!=D6_OK);
    CHECK(!std::memcmp(&guard,&previous,sizeof guard));
    OK(c.discard(x.w,11));x.read("discard");
    CHECK(!x.r.cache_valid && !x.r.feedback_valid && !x.r.rows_valid && !x.r.snapshot_valid);
    CHECK(x.r.revision==previous.revision && x.r.enabled);
    x.recover("discard_cold");
    x.control(D6O_DISABLE);x.read("disable");CHECK(!x.r.cache_valid && !x.r.snapshot_valid);
    x.control(D6O_ENABLE);x.recover("enable_cold");
    x.control(D6O_CLEAR_QUAT);x.recover("quat_cold");
    x.run("dt_change",D6_REUSE_TIME_STEP_CHANGED,h/2);x.run("dt_ready",D6_REUSE_READY,h/2);
    x.run("dt_restore",D6_REUSE_TIME_STEP_CHANGED);
    x.change(D6O_MASS,2);x.run("mass_change",D6_REUSE_MASS_CHANGED);x.run("mass_ready");
    x.change(D6O_POSE,.0625f);x.run("teleport",D6_REUSE_EXTERNAL_POSE_CHANGED);x.run("pose_ready");
    ++x.cfg.position_iterations;x.config();x.run("budget",D6_REUSE_SOLVER_POLICY_CHANGED);x.run("budget_ready");
    for(auto bit:{D6O_STORED,D6O_RESTART,D6O_WARM,D6O_SCALED,D6O_MIXED,D6O_PREPARED,D6O_BASIS_CHANGE,D6O_MOVING,D6O_MOVING_MIXED}){
        x.cfg.flags^=bit;x.config();x.run("policy_change",D6_REUSE_SOLVER_POLICY_CHANGED);x.run("policy_ready");
        x.cfg.flags^=bit;x.config();x.run("policy_restore",D6_REUSE_SOLVER_POLICY_CHANGED);x.run("policy_restored");
    }
    x.j.desc.axis[1].motion=D6_FREE;x.update();x.recover("axis_removed");CHECK(x.r.count==1);
    x.j.desc.axis[2].motion=D6_LOCKED;x.update();x.recover("axis_added");CHECK(x.r.count==2);
    x.j.desc.preprocessing=D6_PRE_SORT;x.update();x.recover("sorted");
    // Translation changes the world-end lock arm. Explicit moving prediction
    // is required for the second step after the new motor starts.
    x.cfg.flags|=D6O_MOVING;x.config();
    x.j.desc.axis[1].drive={0,16,4,0,1};x.j.desc.axis[1].target_velocity=8;x.update();x.recover("drive_added");
    x.cfg.flags&=~D6O_MOVING;x.config();
    x.run("moving_off",D6_REUSE_SOLVER_POLICY_CHANGED);x.run("arm_changed",D6_REUSE_BASIS_CHANGED);
    x.cfg.flags|=D6O_MOVING;x.config();
    x.run("moving_on",D6_REUSE_SOLVER_POLICY_CHANGED);x.run("arm_reused");
    x.j.desc.axis[1].drive={0,16,1,0,1};x.update();x.recover("bound_changed");
    OK(params.set_parameters(x.w,11,&x.j.desc,sizeof x.j.desc));x.recover("explicit_setter");
    OK(o.remove_joint(x.w,11));CHECK(c.read(x.w,11,&guard,sizeof guard)!=D6_OK);
    x.b.id=2;OK(o.add_body(x.w,&x.b,sizeof x.b));x.j.bodies[1]=2;
    OK(o.add_joint(x.w,&x.j,sizeof x.j));x.recover("new_endpoint_same_id");
    x.j.break_force=.0001f;x.update();x.change(D6O_FORCE);OK(x.go());x.read("broken");
    CHECK(x.r.broken && x.r.event_valid && !x.r.snapshot_valid && !x.r.cache_valid && !x.r.enabled);
    OK(c.discard(x.w,11));x.read("discard_broken");CHECK(x.r.broken && x.r.event_valid);
    x.control(D6O_RESET_BREAK);x.j.break_force=std::numeric_limits<float>::max();x.update();
    x.control(D6O_ENABLE);x.recover("repair");
}
void independence(){
    World x;
    auto second=x.b;second.id=2;
    OK(o.add_body(x.w,&second,sizeof second));
    auto other=x.j;other.bodies[1]=2;other.id=22;
    OK(o.add_joint(x.w,&other,sizeof other));
    x.recover("parallel_start");
    D6OCHistoryV2 hot{},again{};
    OK(c.read(x.w,22,&hot,sizeof hot));CHECK(hot.applied[0]==3 && hot.applied[1]==3);
    OK(c.discard(x.w,11));
    OK(c.read(x.w,22,&again,sizeof again));CHECK(!std::memcmp(&hot,&again,sizeof hot));
    x.run("independent_discard",D6_REUSE_NO_HISTORY);
    OK(c.read(x.w,22,&again,sizeof again));CHECK(again.had_history && again.applied[0]==3 && again.applied[1]==3);
    x.run("independent_warm");
    x.change(D6O_SLEEP);OK(x.go());x.read("sleep");
    CHECK(!x.r.cache_valid && !x.r.snapshot_valid && !x.r.rows_valid);
    OK(c.read(x.w,22,&again,sizeof again));CHECK(again.cache_valid && again.applied[0]==3);
    x.change(D6O_WAKE);x.recover("wake");
    auto handle=x.w;OK(o.destroy(handle));x.w=0;
    CHECK(c.read(handle,22,&hot,sizeof hot)==D6X_STALE);
    CHECK(c.discard(handle,22)==D6X_STALE);
}
void policies(){
    for(unsigned bits=0;bits<8;++bits){
        World x(warm,bits);
        x.recover("toggle_start");
        x.j.options=bits^7;x.update();x.recover("toggle_change");
    }
    World empty(warm,all,false,true);empty.recover("zero_rows");CHECK(!empty.r.count);
    World observe(0,all,true);observe.recover("observe_scaled");
    World scaled(warm,all,true);
    const int status=scaled.go();scaled.read("no_scale_permission",status);CHECK(status==D6_SOURCE_REJECTED);
    scaled.cfg.flags|=D6O_SCALED;scaled.config();scaled.recover("scaled_cold");
    for(int i=0;i<3;++i){
        World x;
        x.recover("pre_failure");
        if(i==0)x.cfg.flags|=D6O_CONTACTS|D6O_ISLANDS;
        if(i==1)x.cfg.split_impulse=1;
        if(i==2)x.cfg.solver_mode=1;
        x.config();int rc=x.go();x.read("reject_policy",rc);CHECK(rc==D6_SOURCE_REJECTED);
        CHECK(!x.r.cache_valid && !x.r.snapshot_valid && !x.r.rows_valid && !x.state.motion_valid);
        x.cfg.flags=warm;x.cfg.split_impulse=0;x.cfg.solver_mode=0;x.config();x.recover("retry");
    }
}
void injection(const char* phase){
    World x(!std::strcmp(phase,"capture")?unsigned(D6O_WARM):
            !std::strcmp(phase,"velocity")?unsigned(warm):unsigned(D6O_WARM|D6O_RESTART));
    if(!std::strcmp(phase,"capture")){
        x.change(D6O_FORCE);OK(x.go());x.read("bad_capture");
        CHECK(x.r.cache_valid && x.r.capture==D6_REUSE_INVALID_INPUT && !x.r.snapshot_valid);
        CHECK(!x.r.position_seed_rows && !x.r.velocity_seed_rows);
    }else{
        x.run("prime",D6_REUSE_NO_HISTORY);
        x.change(D6O_FORCE);
        int rc=x.go();char reason[512]{};
        OK(o.last_error(x.w,reason,sizeof reason));
        std::printf("%s failure %s\n",phase,reason);
        CHECK(std::strstr(reason,"invalid or infeasible seed"));
        x.read(phase,rc);
        CHECK(rc==D6_SOURCE_REJECTED && !x.r.cache_valid && !x.r.rows_valid && !x.r.snapshot_valid && !x.state.motion_valid);
        CHECK(!x.a.applied[0] && !x.a.applied[1] && !x.a.candidate.count);
    }
    x.recover("recover_cold");
}
void failure(){
    World x(warm|D6O_ROLLBACK);
    x.run("before_fault",D6_REUSE_NO_HISTORY);CHECK(x.r.cache_valid && x.r.snapshot_valid);
    x.change(D6O_FORCE);
    int rc=x.go();x.read("post_tick_failure",rc);
    CHECK(rc==D6_SOURCE_REJECTED && !x.r.cache_valid && !x.r.rows_valid && !x.r.snapshot_valid && !x.state.motion_valid);
    CHECK(!x.a.applied[0] && !x.a.applied[1] && !x.a.candidate.count);
    x.recover("retry_cold");
}
}
int main(int argc,char** argv)try{
    CHECK(argc==4);logFile=std::fopen(argv[2],"w");CHECK(logFile);
    std::fprintf(logFile,"case,status,flags,options,revision,serial,rows,motion,snapshot,cache,feedback,history,admit,capture,source,active,pos_mask,vel_mask,pos_nonzero,vel_nonzero,broken\n");
    OK(d6x_query(D6X_ABI_V2,sizeof api,&api));OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
    old=!std::strcmp(argv[3],"old");
    if(!old){
        OK(api.extension(session,D6OC_EXT_CACHE,D6X_ABI_V2,sizeof c,&c));
        OK(api.extension(session,D6U_EXT_PARAMETERS,D6X_ABI_V2,sizeof params,&params));
        CHECK(c.history_bytes==sizeof(D6OCHistoryV2));
    }
    if(!std::strcmp(argv[3],"fault"))failure();
    else if(!old && std::strcmp(argv[3],"normal"))injection(argv[3]);
    else {zero();if(!old){lifecycle();independence();policies();}}
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(logFile)&&!std::fclose(logFile));std::printf("PUBLIC %s PASS\n",argv[3]);return 0;
}catch(const std::exception& e){std::fprintf(stderr,"%s %s\n",action,e.what());return 1;}
