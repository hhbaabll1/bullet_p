// Public client for the separate L09 group worker only.
#define main prior17main
#include "public.cpp"
#undef main
#include <cstddef>

namespace {
constexpr const char* stage18[]={"","setup_after","position_iteration","velocity_iteration","finish_before","finish_after"};
constexpr const char* mode18[]={"unit","scaled","stored"};
template<class T> bool exact18(const T& a,const T& b){return !std::memcmp(&a,&b,sizeof(T));}
struct Views18 {
    D6OState s[2]{};
    D6OResult r[2]{};
    D6OCHistoryV2 a[2]{};
    D6OStats stats{};
    explicit Views18(World& x):stats(x.stats){
        for(int k=0;k<2;++k){
            const auto bid=k+1,jid=bid*11;
            OK(o.state(x.w,bid,&s[k],sizeof s[k]));
            OK(o.result(x.w,jid,&r[k],sizeof r[k]));
            OK(c.read(x.w,jid,&a[k],sizeof a[k]));
            CHECK(s[k].id==unsigned(bid) && r[k].id==unsigned(jid) && a[k].id==unsigned(jid));
            CHECK(r[k].rows_valid==a[k].rows_valid && r[k].cache_valid==a[k].cache_valid &&
                  r[k].snapshot_valid==a[k].snapshot_valid && r[k].revision==a[k].revision);
        }
    }
    void compare(const Views18& b)const{
        CHECK(exact18(stats,b.stats) && exact18(s,b.s) && exact18(r,b.r) && exact18(a,b.a));
    }
    void successful(unsigned serial,bool hot)const{
        CHECK(stats.requested==1 && stats.completed==1 && stats.total==serial &&
              stats.position_phases==2 && stats.velocity_phases==2 && !stats.contacts);
        for(int i=0;i<2;++i){
            auto& row=r[i];auto& hist=a[i];
            CHECK(s[i].motion_valid && s[i].motion_substep==serial && row.rows_valid && row.count==2);
            CHECK(row.enabled && !row.broken && !row.event_valid && row.feedback_valid &&
                  row.feedback.substep==serial && row.feedback.rows==2 && row.feedback.force.x!=0);
            CHECK(row.snapshot_valid && row.snapshot_substep==serial && row.cache_valid &&
                  row.cache_substep==serial && hist.world_substep==serial && row.capture==D6_REUSE_READY);
            CHECK(row.admission==(hot?D6_REUSE_READY:D6_REUSE_NO_HISTORY));
            CHECK(bool(hist.had_history)==hot && hist.applied[0]==(hot?3u:0u) && hist.applied[1]==(hot?3u:0u));
            CHECK(row.position_seed_rows==hist.applied[0] && row.velocity_seed_rows==hist.applied[1]);
            if(hot)CHECK(hist.nonzero[0] && hist.nonzero[1]);
        }
    }
    int failed(const Views18& before,bool rollback)const{
        CHECK(exact18(stats,before.stats));
        int changed=0;
        for(int i=0;i<2;++i){
            if(rollback)CHECK(!std::memcmp(&s[i],&before.s[i],offsetof(D6OState,motion_valid)));
            CHECK(!s[i].motion_valid && !r[i].rows_valid && !r[i].cache_valid &&
                  !r[i].snapshot_valid && !r[i].feedback_valid && !r[i].broken && !r[i].event_valid);
            CHECK(a[i].world_substep==1 && !a[i].applied[0] && !a[i].applied[1] && !a[i].candidate.count);
            changed+=!exact18(s[i].linear,before.s[i].linear);
        }
        return changed;
    }
};
void second18(World& x){
    auto b=x.b;b.id=2;OK(o.add_body(x.w,&b,sizeof b));
    auto j=x.j;j.id=22;j.bodies[1]=2;OK(o.add_joint(x.w,&j,sizeof j));
}
void loads18(World& x,bool initialize){
    for(int k=0;k<2;++k){
        D6OChange q{};q.version=D6X_ABI_V2;q.size=sizeof q;q.id=k+1;
        if(initialize){
            q.action=D6O_VELOCITY;q.linear={float(1+k),float(-1-k),0};
            OK(o.change(x.w,&q,sizeof q));
        }
        q.action=D6O_FORCE;q.linear={float(8+4*k),float(-4-2*k),0};
        OK(o.change(x.w,&q,sizeof q));
    }
}
int inject18(World& x,int selector){
    int rc=x.go(h,selector,h);
    char text[512]{},expected[96]{};
    OK(o.last_error(x.w,text,sizeof text));
    std::snprintf(expected,sizeof expected,"L09_GROUP_CLEAN_%d",selector);
    if(!std::strstr(text,expected))std::fprintf(stderr,"expected %s got %d %s\n",expected,rc,text);
    CHECK(rc==D6_SOURCE_REJECTED && std::strstr(text,expected));
    return rc;
}
void run18(int mode,int target,int stage,bool rollback){
    action=stage18[stage];
    const unsigned flags=D6O_WARM|D6O_RESTART|D6O_ISLANDS|(rollback?D6O_ROLLBACK:0)|
        (mode==1?D6O_SCALED:mode==2?D6O_STORED:0);
    World actual(flags,all,mode==1),manual(flags,all,mode==1);
    for(auto* x:{&actual,&manual}){second18(*x);loads18(*x,false);OK(x->go(h,1));}
    Views18 prime(actual);prime.compare(Views18(manual));prime.successful(1,false);
    // Only the two locked DOFs get initial velocities, so the number of
    // changed bodies after rejection exposes actual group writeback.
    loads18(actual,true);loads18(manual,true);
    Views18 before(actual);before.compare(Views18(manual));
    const int key=target*10+stage;
    int rc=inject18(actual,100+key);
    CHECK(inject18(manual,200+key)==rc);
    Views18 fail(actual);fail.compare(Views18(manual));
    const int changed=fail.failed(before,rollback);
    CHECK(changed==(rollback?0:target-1+int(stage==5)));
    for(int retry=1;retry<=3;++retry){
        for(auto* x:{&actual,&manual}){
            if(retry>1)loads18(*x,false);
            OK(x->go(h,1));
        }
        Views18 v(actual);v.compare(Views18(manual));v.successful(retry+1,retry>1);
        std::fprintf(logFile,"%s,%d,%s,%d,%d,%d,%d,%llu,%u,%u,%u,%u,%u,%u,%u,%u,1\n",
            mode18[mode],target,stage18[stage],int(rollback),rc,changed,retry,
            (unsigned long long)v.stats.total,v.stats.position_phases,v.stats.velocity_phases,
            v.r[0].count,v.r[1].count,v.a[0].applied[0],v.a[0].applied[1],v.a[1].applied[0],v.a[1].applied[1]);
        CHECK(!std::fflush(logFile));
    }
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);logFile=std::fopen(argv[2],"wx");CHECK(logFile);
    std::fprintf(logFile,"mode,target,stage,rollback,status,changed_velocities,retry,serial,position_phases,velocity_phases,rows1,rows2,pos_mask1,vel_mask1,pos_mask2,vel_mask2,explicit_cleanup_equal\n");
    OK(d6x_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
    OK(api.extension(session,D6OC_EXT_CACHE,D6X_ABI_V2,sizeof c,&c));
    CHECK(c.history_bytes==sizeof(D6OCHistoryV2));
    for(int mode=0;mode<3;++mode)for(int target=1;target<=2;++target)
        for(int stage=1;stage<=5;++stage)for(bool rollback:{false,true}){
            std::fprintf(stderr,"L09 mode=%s target=%d stage=%s rollback=%d\n",mode18[mode],target,stage18[stage],int(rollback));
            run18(mode,target,stage,rollback);
        }
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(logFile) && !std::fclose(logFile));
    std::puts("L09_GROUP PASS cases=60 workers=120 injections=120 matched_retries=180");return 0;
}catch(const std::exception& e){std::fprintf(stderr,"L09 %s: %s\n",action,e.what());return 1;}
