// Public ABI only. Compile against the step 17 fixture, run separately with
// the frozen, production and post-tick injection workers.
#define main prior17main
#include "public.cpp"
#undef main
#include <cstddef>

namespace {
constexpr float huge18=std::numeric_limits<float>::max();
constexpr float nan18=std::numeric_limits<float>::quiet_NaN();
constexpr float inf18=std::numeric_limits<float>::infinity();
template<class T> bool eq18(const T& l,const T& r){return !std::memcmp(&l,&r,sizeof(T));}

struct View18 {
    D6OState s{};
    D6OResult r{};
    D6OCHistoryV2 a{};
    D6OJoint j{};
    D6OWorld cfg{};
    explicit View18(World& x) {
        OK(o.state(x.w,1,&s,sizeof s));
        OK(o.result(x.w,11,&r,sizeof r));
        OK(c.read(x.w,11,&a,sizeof a));
        OK(o.get_joint(x.w,11,&j,sizeof j));
        OK(o.get_world(x.w,&cfg,sizeof cfg));
        CHECK(a.rows_valid==r.rows_valid && a.snapshot_valid==r.snapshot_valid &&
              a.cache_valid==r.cache_valid && a.cache_substep==r.cache_substep);
    }
    bool same(const View18& y)const{
        return eq18(s,y.s)&&eq18(r,y.r)&&eq18(a,y.a)&&eq18(j,y.j)&&eq18(cfg,y.cfg);
    }
    bool physical(const View18& y)const{
        return !std::memcmp(&s,&y.s,offsetof(D6OState,motion_valid));
    }
    bool hot()const{
        return r.enabled && !r.broken && s.motion_valid && r.rows_valid && r.feedback_valid &&
               r.snapshot_valid && r.cache_valid && r.admission==D6_REUSE_READY &&
               r.position_seed_rows && r.velocity_seed_rows;
    }
    void cleared()const{
        CHECK(!s.motion_valid && !r.rows_valid && !r.feedback_valid && !r.snapshot_valid &&
              !r.cache_valid && !a.applied[0] && !a.applied[1] && !a.candidate.count);
    }
    void record(const char* name,int code,int variant=0,int same=-1,float dt=0)const{
        const auto& f=r.event_valid?r.event:r.feedback;
        std::fprintf(logFile,"%s,%d,%d,%u,%u,%d,%llu,%u,%u,%u,%u,%u,%d,%u,%u,%u,%u,%u,%llu,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
            name,code,variant,unsigned(bool(cfg.flags&D6O_ROLLBACK)),j.options,same,
            (unsigned long long)s.motion_substep,r.rows_valid,s.motion_valid,r.feedback_valid,
            r.snapshot_valid,r.cache_valid,int(r.admission),r.enabled,r.broken,r.event_valid,
            r.force_exceeded,r.torque_exceeded,(unsigned long long)f.substep,
            f.force.x,f.force.y,f.force.z,f.torque.x,f.torque.y,f.torque.z,dt);
        CHECK(!std::fflush(logFile));
    }
};
void load18(World& x,D6Vec3 f,D6Vec3 t){
    D6OChange q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.id=1;q.action=D6O_FORCE;
    q.linear=f;q.angular=t;
    OK(o.change(x.w,&q,sizeof q));
}
void prime18(World& x){
    for(int i=0;i<2;++i){x.change(D6O_FORCE);OK(x.go(h,2));}
    CHECK(x.stats.total==2 && View18(x).hot());
}
void rejected18(World& x,const char* name,float dt,int n,float fixed,int expect,int variant){
    action=name;
    View18 before(x);
    CHECK(before.hot());
    auto stats=x.stats;
    int rc=x.go(dt,n,fixed);
    View18 after(x);
    const bool same=before.same(after);
    after.record(name,rc,variant,same,dt);
    CHECK(rc==expect && eq18(stats,x.stats));
    CHECK(before.physical(after) && eq18(before.cfg,after.cfg) && eq18(before.j,after.j));
    if(old){
        // A negative control must actually lose the last good views.
        CHECK(!same && !after.s.motion_valid && !after.r.rows_valid && after.r.feedback_valid &&
              after.r.snapshot_valid && after.r.cache_valid);
    }else CHECK(same);
}
void times18(unsigned rollback){
    float largeFixed;
    uint32_t bits=0x7d23d70a;
    std::memcpy(&largeFixed,&bits,sizeof largeFixed);
    struct Bad{const char* name;float dt;int n;float fixed;};
    const Bad cases[]={
        {"negative_dt",-h,1,h},{"nan_dt",nan18,1,h},{"infinite_dt",inf18,1,h},
        {"negative_max_substeps",h,-1,h},{"zero_fixed",h,1,0},
        {"negative_fixed",h,1,-h},{"nan_fixed",h,1,nan18},{"infinite_fixed",h,1,inf18},
        {"int_quotient",1,1,std::ldexp(1.f,-31)},{"float_quotient",huge18,1,.125f},
        {"remainder_overflow",huge18,1,largeFixed},{"variable_negative",-h,0,nan18},
        {"variable_infinite",inf18,0,h},{"variable_nan",nan18,0,h}
    };
    World x(warm|rollback);prime18(x);
    int i=0;
    for(auto bad:cases){
        OK(x.go(h/2,2));CHECK(!x.stats.completed);
        x.change(D6O_FORCE);
        rejected18(x,bad.name,bad.dt,bad.n,bad.fixed,D6_INVALID,i);
        OK(x.go(h/2,2));
        View18 retry(x);
        retry.record("time_retry",0,i);
        CHECK(x.stats.completed==1 && x.stats.total==uint64_t(i+3) && retry.hot() &&
              retry.r.cache_substep==x.stats.total && retry.r.feedback.force.x!=0);
        ++i;
    }
    OK(x.go(.75f*huge18,1,huge18));CHECK(!x.stats.completed);
    x.change(D6O_FORCE);
    rejected18(x,"accumulator_overflow",.75f*huge18,1,huge18,D6_INVALID,i);
    OK(x.go(h,0,nan18));CHECK(x.stats.completed==1 && View18(x).hot());
    View18(x).record("variable_ignores_fixed",0);
}
void edits18(unsigned rollback){
    World x(warm|rollback);prime18(x);x.change(D6O_FORCE);
    View18 before(x);
    auto check=[&](const char* label,int code,int want=D6_INVALID){
        action=label;View18 v(x);v.record(label,code,0,v.same(before));
        CHECK(code==want && v.same(before));
    };
    auto cfg=x.cfg;
    cfg.position_iterations=0;check("zero_position_iterations",o.configure(x.w,&cfg,sizeof cfg));
    cfg=x.cfg;cfg.velocity_iterations=-1;check("negative_velocity_iterations",o.configure(x.w,&cfg,sizeof cfg));
    cfg=x.cfg;cfg.flags|=1u<<31;check("unknown_flags",o.configure(x.w,&cfg,sizeof cfg));
    cfg=x.cfg;cfg.cfm=-1;check("negative_cfm",o.configure(x.w,&cfg,sizeof cfg));
    cfg=x.cfg;cfg.gravity.y=nan18;check("nan_gravity",o.configure(x.w,&cfg,sizeof cfg));
    auto j=x.j;
    j.disable_collision^=1;check("topology",o.update(x.w,&j,sizeof j));
    j=x.j;j.break_force=-1;check("negative_break",o.update(x.w,&j,sizeof j));
    j=x.j;j.break_torque=nan18;check("nan_torque",o.update(x.w,&j,sizeof j));
    j=x.j;j.options|=1u<<30;check("unknown_options",o.update(x.w,&j,sizeof j));
    check("duplicate_joint",o.add_joint(x.w,&x.j,sizeof x.j),D6X_DUPLICATE_ID);
    check("duplicate_body",o.add_body(x.w,&x.b,sizeof x.b),D6X_DUPLICATE_ID);
    check("attached_body",o.remove_body(x.w,1),D6_BUSY);
    D6OChange q{};q.version=D6X_ABI_V2;q.size=sizeof q;q.id=1;q.action=D6O_MASS;
    check("zero_mass",o.change(x.w,&q,sizeof q));
    q.action=D6O_KINEMATIC_TARGET;q.pose=x.b.pose;
    check("dynamic_target",o.change(x.w,&q,sizeof q));
    q.action=D6O_FORCE;q.linear.x=4;q.angular.z=nan18;
    check("invalid_torque",o.change(x.w,&q,sizeof q));
    D6OStep t{D6X_ABI_V2,sizeof t,h,h,2,1};
    auto stats=x.stats;
    check("reserved_step",o.step(x.w,&t,sizeof t,&x.stats,sizeof x.stats));
    CHECK(eq18(stats,x.stats));
    OK(x.go(h,2));CHECK(x.stats.total==3 && View18(x).hot());
    View18(x).record("edit_retry",0);
}
void domains18(){
    const char* cases[]={"collision_mask","ccd_threshold","kinematic","phase_point",
                         "native_point","disabled_phase_point","disabled_native_point"};
    for(int i=0;i<7;++i){
        action=cases[i];
        World x(warm|D6O_ROLLBACK);prime18(x);
        D6OBody b=x.b;b.id=2;b.pose.p.y=10;
        if(i==0)b.mask=1;
        if(i==1){b.ccd_threshold=.1f;b.ccd_radius=.05f;}
        if(i==2){b.flags=D6O_KINEMATIC;b.mass=0;b.inertia={};}
        OK(o.add_body(x.w,&b,sizeof b));
        if(i>=3){
            auto j=x.j;j.kind=(i&1)?D6O_P2P:D6O_NATIVE_P2P;
            j.id=22;j.bodies[1]=2;j.options=0;
            OK(o.add_joint(x.w,&j,sizeof j));
            if(i>=5)OK(o.control(x.w,22,D6O_DISABLE,nullptr,0));
        }
        x.change(D6O_FORCE);
        D6OState s{},t{};OK(o.state(x.w,2,&s,sizeof s));
        rejected18(x,cases[i],h,1,h,D6_SOURCE_REJECTED,i);
        OK(o.state(x.w,2,&t,sizeof t));CHECK(eq18(s,t));
        if(i>=3)OK(o.remove_joint(x.w,22));
        OK(o.remove_body(x.w,2));
        OK(x.go(h,1));CHECK(x.stats.total==3 && View18(x).hot());
        View18(x).record("domain_retry",0,i);
    }
}

void verify18(const D6OResult& r,float dt,uint64_t serial){
    const auto& f=r.feedback;
    CHECK(r.feedback_valid && f.dt==dt && f.rows==r.count && f.substep==serial);
    D6Vec3 l{},a{};
    auto add=[](D6Vec3& v,D6Vec3 j,float z){v.x+=j.x*z;v.y+=j.y*z;v.z+=j.z*z;};
    for(unsigned i=0;i<r.count;++i){
        const auto& row=r.prepared[i];
        auto z=r.diag[i].velocity_impulse;
        CHECK(std::isfinite(z));
        if(row.flags&D6_OUTPUT_FORCE){add(l,row.linear0,z);add(a,row.angular0,z);}
    }
    auto p=f.offset;
    a.x-=p.y*l.z-p.z*l.y;a.y-=p.z*l.x-p.x*l.z;a.z-=p.x*l.y-p.y*l.x;
    auto matches=[&](D6Vec3 v,D6Vec3 j){return v.x==j.x/dt && v.y==j.y/dt && v.z==j.z/dt;};
    CHECK(matches(f.force,l) && matches(f.torque,a));
}
void feedback18(){
    action="feedback";
    for(int i=0;i<4;++i){
        World x(warm|D6O_MOVING|D6O_SCALED,all,bool(i&1),true);
        x.j.desc.frame[0].p.y=x.j.desc.frame[1].p.y=.25f;
        x.j.desc.axis[0].drive={0,128,8,0,unsigned(i>>1)};
        x.j.desc.axis[0].target_velocity=10;
        x.j.desc.axis[1].drive={0,128,4,0,unsigned(!(i>>1))};
        x.j.desc.axis[1].target_velocity=-5;
        x.j.desc.angular_locked=4;
        x.update();
        load18(x,{0,0,0},{0,0,2});
        OK(x.go(h,1));View18 v(x);v.record("output_mask_and_offset",0,i);
        verify18(v.r,h,1);
        bool excluded=false;
        for(unsigned k=0;k<v.r.count;++k)if(!(v.r.prepared[k].flags&D6_OUTPUT_FORCE) &&
             v.r.diag[k].velocity_impulse!=0)excluded=true;
        CHECK(excluded && v.r.feedback.offset.y==.25f);
        CHECK((v.r.feedback.force.x!=0)==bool(i>>1) && (v.r.feedback.force.y!=0)==!(i>>1));
    }
    World z(warm,all,false,true);
    OK(z.go());View18 empty(z);empty.record("empty_feedback",0);
    CHECK(empty.r.rows_valid && !empty.r.count);verify18(empty.r,h,1);
}
void break18(){
    for(int kind=1;kind<=3;++kind)for(float dt:{h,h*2,h*4}){
        float f=0,t=0;
        for(int variant=0;variant<5;++variant){
            action="threshold";
            World x(warm|D6O_ROLLBACK,variant==4?(all&~D6O_FEEDBACK):all,false,true);
            if(kind&1)x.j.desc.axis[0].motion=D6_LOCKED;
            if(kind&2)x.j.desc.angular_locked=4;
            auto threshold=[&](float v){
                if(!variant || !v)return huge18;
                return variant==1?v:std::nextafter(v,variant==2?huge18:0.f);
            };
            x.j.break_force=threshold(f);x.j.break_torque=threshold(t);x.update();
            load18(x,{kind&1?8.f:0.f,0,0},{0,0,kind&2?4.f:0.f});
            OK(x.go(dt,1,dt));View18 v(x);v.record("threshold",0,10*kind+variant,-1,dt);
            const auto& r=v.r;
            if(variant<3){
                CHECK(r.enabled && !r.broken && !r.event_valid);
                verify18(r,dt,1);
                if(!variant){
                    f=std::fabs(r.feedback.force.x);t=std::fabs(r.feedback.torque.z);
                    CHECK(bool(f)==bool(kind&1) && bool(t)==bool(kind&2));
                }else CHECK(std::fabs(r.feedback.force.x)==f && std::fabs(r.feedback.torque.z)==t);
                continue;
            }
            CHECK(!r.enabled && r.broken && r.event_valid && !r.feedback_valid &&
                  !r.cache_valid && !r.snapshot_valid && !r.rows_valid);
            CHECK(bool(r.force_exceeded)==bool(kind&1) && bool(r.torque_exceeded)==bool(kind&2));
            CHECK(r.force_threshold==x.j.break_force && r.torque_threshold==x.j.break_torque);
            CHECK(r.event.substep==1 && r.event.dt==dt &&
                  std::fabs(r.event.force.x)==f && std::fabs(r.event.torque.z)==t);
            int rc=o.control(x.w,11,D6O_ENABLE,nullptr,0);
            View18 blocked(x);blocked.record("enable_while_broken",rc,10*kind+variant,v.same(blocked),dt);
            CHECK(rc==D6_SOURCE_REJECTED && v.same(blocked));
            OK(x.go(dt*2,2,dt));View18 later(x);
            CHECK(later.r.event_valid && later.r.broken && eq18(later.r.event,r.event));
            later.record("held_event",0,10*kind+variant,-1,dt);
            x.control(D6O_RESET_BREAK);View18 reset(x);
            CHECK(!reset.r.enabled && !reset.r.event_valid && !reset.r.broken);
            x.j.break_force=x.j.break_torque=huge18;x.update();x.control(D6O_ENABLE);
            x.change(D6O_FORCE);OK(x.go(dt,1,dt));View18 retry(x);
            retry.record("repaired",0,10*kind+variant,-1,dt);
            CHECK(retry.r.enabled && !retry.r.broken && !retry.r.event_valid &&
                  retry.r.cache_valid && !retry.r.position_seed_rows && !retry.r.velocity_seed_rows);
            CHECK(bool(retry.r.feedback_valid)==(variant!=4));
        }
    }
}
void solveReject18(unsigned rollback){
    action="in_solver_failure";
    World x(warm|rollback);prime18(x);
    x.cfg.split_impulse=1;x.config();load18(x,{8,0,2},{0,0,4});
    View18 before(x);auto stats=x.stats;
    int rc=x.go(h,1);View18 after(x);
    after.record(action,rc,0,before.same(after));
    CHECK(rc==D6_SOURCE_REJECTED && eq18(stats,x.stats));
    after.cleared();
    if(rollback)CHECK(before.physical(after));
    x.cfg.split_impulse=0;x.config();
    x.change(D6O_CLEAR);x.change(D6O_FORCE);
    OK(x.go(h,1));View18 cold(x);cold.record("solver_retry_cold",0);
    CHECK(cold.r.rows_valid && cold.r.cache_valid && !cold.r.position_seed_rows && !cold.r.velocity_seed_rows);
    x.change(D6O_FORCE);OK(x.go(h,1));View18 hot(x);hot.record("solver_retry_hot",0);CHECK(hot.hot());
}
void fault18(unsigned rollback,int mode){
    // 0: break on first internal step of this call. 1: already committed
    // before this call. 2: live cache from a successful prior call.
    action="post_tick_fault";
    World x(warm|rollback);
    if(mode!=2){x.j.break_force=.125f;x.update();}
    if(mode){x.change(D6O_FORCE);OK(x.go(h,2));CHECK(x.stats.total==1);}
    OK(x.go(h/2,2));CHECK(!x.stats.completed);
    load18(x,{8,0,2},{0,0,4});View18 before(x);
    CHECK(bool(before.r.event_valid)==(mode==1) && bool(before.r.cache_valid)==(mode==2));
    auto stats=x.stats;
    int rc=x.go(mode?h/2:h*1.5f,2);
    char reason[512]{};OK(o.last_error(x.w,reason,sizeof reason));
    CHECK(std::strstr(reason,"second post-tick"));
    View18 after(x);after.record(action,rc,mode,before.same(after));
    CHECK(rc==D6_SOURCE_REJECTED && eq18(stats,x.stats));
    after.cleared();
    if(rollback)CHECK(before.physical(after));
    else CHECK(!before.physical(after));
    bool held=mode==1 || (!rollback && mode==0);
    CHECK(bool(after.r.broken)==held && bool(after.r.event_valid)==held && bool(after.r.enabled)!=held);
    if(held)CHECK(after.r.event.substep==1);
    if(mode==1)CHECK(eq18(before.r.event,after.r.event));
    OK(x.go(rollback?h/2:h,2));
    View18 retry(x);retry.record("post_tick_retry",0,mode);
    CHECK(x.stats.completed==1 && x.stats.total==uint64_t(rollback && !mode?1:2));
    if(mode!=2){
        CHECK(retry.r.broken && retry.r.event_valid && retry.r.event.substep==1);
        if(held)CHECK(eq18(after.r.event,retry.r.event));
    }else{
        CHECK(retry.r.cache_valid && !retry.r.position_seed_rows && !retry.r.velocity_seed_rows);
        x.change(D6O_FORCE);OK(x.go(h,2));View18 live(x);live.record("post_tick_next",0,mode);
        CHECK(live.r.cache_valid && live.r.feedback_valid && live.r.rows_valid);
    }
}
}
int main(int argc,char** argv)try{
    CHECK(argc==4);
    old=!std::strcmp(argv[3],"old");
    bool fault=!std::strcmp(argv[3],"fault");
    CHECK(old || fault || !std::strcmp(argv[3],"normal"));
    logFile=std::fopen(argv[2],"wx");CHECK(logFile);
    std::fprintf(logFile,"case,status,variant,rollback,options,same_views,motion_serial,rows,motion,feedback,snapshot,cache,admit,enabled,broken,event,force_exceeded,torque_exceeded,feedback_serial,fx,fy,fz,tx,ty,tz,dt\n");
    OK(d6x_query(D6X_ABI_V2,sizeof api,&api));OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
    OK(api.extension(session,D6OC_EXT_CACHE,D6X_ABI_V2,sizeof c,&c));
    CHECK(c.history_bytes==sizeof(D6OCHistoryV2));
    for(unsigned rollback:{0u,unsigned(D6O_ROLLBACK)}){
        if(fault){for(int mode=0;mode<3;++mode)fault18(rollback,mode);}
        else{
            times18(rollback);
            if(!old){edits18(rollback);solveReject18(rollback);}
        }
    }
    if(!fault){domains18();if(!old){feedback18();break18();}}
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(logFile)&&!std::fclose(logFile));
    std::printf("D6O lifecycle %s PASS\n",argv[3]);return 0;
}catch(const std::exception& e){std::fprintf(stderr,"D6O lifecycle %s %s\n",action,e.what());return 1;}
