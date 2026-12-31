#include "protocol.hpp"
#include "internal.hpp"
#include <spawn.h>
#include <sys/wait.h>
#include <sys/types.h>
#include <unistd.h>
#include <dlfcn.h>
#include <climits>
#include <cfloat>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <string>
#include <stdexcept>

extern "C" D6Status d6x_core_query(uint32_t,uint32_t,D6XApiV2*);
namespace {
using namespace wire;
using H=D6XHandle;
using namespace d6x::impl;
#include "defaults.inc"
D6XApiV2 base{};
std::once_flag init;
D6Status msg(D6Status code,char* out,uint32_t bytes){
    if(code!=D6O_DISCONNECTED && code!=D6O_NO_BODY)return base.message(code,out,bytes);
    const char* s=code==D6O_DISCONNECTED?"original solver disconnected":"body not found";
    if(!out)return D6_INVALID;
    if(bytes<=std::strlen(s))return D6_BUFFER_SIZE;
    std::strcpy(out,s);return D6_OK;
}
D6Status makeDefaults(D6OWorld* w,uint32_t n,D6OBody* b,uint32_t m,D6OJoint* j,uint32_t z){
    if(!w||!b||!j)return D6_INVALID;
    if(n!=sizeof(*w)||m!=sizeof(*b)||z!=sizeof(*j))return D6_BUFFER_SIZE;
    D6InputV1 input{};
    if(auto rc=defaults(&input,sizeof input))return rc;
    *w={};w->version=D6X_ABI_V2;w->size=n;
    w->position_iterations=4;w->velocity_iterations=1;w->iterations=10;
    w->solver_mode=D6O_SIMD;w->erp=w->erp2=w->friction_erp=.2f;w->restitution_threshold=.2f;
    *b={};b->version=w->version;b->size=m;b->shape=D6O_SPHERE;b->flags=D6O_NEVER_SLEEP;
    b->mass=1;b->inertia={1,1,1};b->dimensions.x=.125f;b->pose.q.w=1;
    b->group=1;b->friction=.5f;b->anisotropy={1,1,1};
    *j={};j->version=w->version;j->size=z;j->kind=D6O_D6;
    j->break_force=j->break_torque=FLT_MAX;j->desc=input.desc;
    j->use_world_erp=1;j->erp=.2f;j->damping=1;
    return D6_OK;
}
bool workerPath(char (&path)[PATH_MAX]){
    Dl_info info{};
    if(!dladdr(reinterpret_cast<void*>(&workerPath),&info)||!realpath(info.dli_fname,path))return false;
    auto* name=std::strrchr(path,'/');
    constexpr char file[]="d6-original-fp32";
    if(!name||size_t(name+1-path)+sizeof file>sizeof path)return false;
    std::memcpy(name+1,file,sizeof file);
    return access(path,X_OK)==0;
}
struct Channel {
    std::thread::id owner=std::this_thread::get_id();
    H session=0;
    pid_t pid=-1;
    int fd=-1;
    char last[384]{};
    bool launch(){
        char path[PATH_MAX];
        if(!workerPath(path))return false;
        posix_spawn_file_actions_t actions;
        if(posix_spawn_file_actions_init(&actions))return false;
        int pair[2];
        if(socketpair(AF_UNIX,SOCK_SEQPACKET|SOCK_CLOEXEC,0,pair)){
            posix_spawn_file_actions_destroy(&actions);return false;
        }
        char* args[]={path,nullptr};
        char locale[]="LC_ALL=C",threads[]="OMP_NUM_THREADS=1",san[]="ASAN_OPTIONS=detect_leaks=1:halt_on_error=1",ub[]="UBSAN_OPTIONS=halt_on_error=1";
        char* env[]={locale,threads,san,ub,nullptr};
        pid_t child=-1;
        bool ok=!posix_spawn_file_actions_adddup2(&actions,pair[1],3)
          && !posix_spawn_file_actions_addclosefrom_np(&actions,4)
          && !posix_spawn(&child,path,&actions,nullptr,args,env);
        posix_spawn_file_actions_destroy(&actions);
        close(pair[1]);
        if(!ok){close(pair[0]);return false;}
        fd=pair[0];pid=child;return true;
    }
    D6Status finish(){
        D6Status rc=D6_OK;
        if(fd!=-1){
            Command cmd{};cmd.op=Stop;
            if(!sendPacket(fd,&cmd,sizeof cmd))rc=D6O_DISCONNECTED;
            close(fd);fd=-1;
        }
        if(pid>0){
            int code=0;pid_t result;
            do{ result=waitpid(pid,&code,0); }while(result<0&&errno==EINTR);
            if(result<0||!WIFEXITED(code)||WEXITSTATUS(code)!=0)rc=D6O_DISCONNECTED;
            pid=-1;
        }
        if(session){unpin(session);session=0;}
        return rc;
    }
    ~Channel(){finish();}
    D6Status call(const Command& c,void* out,uint32_t bytes){
        Reply r;
        auto got=sendPacket(fd,&c,sizeof c)?readPacket(fd,&r,sizeof r):-1;
        if(got<ssize_t(offset)||r.tag!=magic||r.count>sizeof r.bytes||
            got!=ssize_t(offset+r.count)||(!r.rc&&r.count!=bytes)){
            std::strcpy(last,"worker or protocol failure, destroy this world");return D6O_DISCONNECTED;
        }
        if(r.rc){
            if(r.message[0])std::snprintf(last,sizeof last,"%.*s",int(sizeof(last)-1),r.message);
            else msg(r.rc,last,sizeof last);
            return r.rc;
        }
        if(bytes)std::memcpy(out,r.bytes,bytes);
        return D6_OK;
    }
};
struct Worlds {
    std::mutex lock;
    std::map<H,std::unique_ptr<Channel>> entries;
};
Worlds& worlds(){static Worlds reg;return reg;}
template<class F>D6Status withWorld(H h,F fn) noexcept {
    try{
        auto& r=worlds();Channel* channel;
        {
            std::lock_guard<std::mutex> lock(r.lock);
            auto it=r.entries.find(h);
            if(it==r.entries.end()||it->second->owner!=std::this_thread::get_id())return D6X_STALE;
            channel=it->second.get();
        }
        return fn(*channel);
    }catch(...){return D6_INTERNAL;}
}
template<class T>D6Status check(const T* d,uint32_t n){
    if(!d)return D6_INVALID;
    if(n!=sizeof(T)||d->size!=n)return D6_BUFFER_SIZE;
    if(d->version!=D6X_ABI_V2)return D6_ABI_MISMATCH;
    return D6_OK;
}
D6Status create(H session,const D6OWorld* d,uint32_t n,H* out) noexcept{
    if(!out)return D6_INVALID;
    if(auto rc=check(d,n))return rc;
    try{
        auto c=std::make_unique<Channel>();
        d6::Session t;
        if(auto rc=pin(session,t))return rc;
        c->session=session;
        if(!c->launch())return D6_OPEN_FAILED;
        Command cmd{};cmd.op=Open;std::memcpy(cmd.bytes,d,n);
        if(auto rc=c->call(cmd,nullptr,0))return rc;
        auto& r=worlds();
        std::lock_guard<std::mutex> lock(r.lock);
        auto id=token();
        if(!r.entries.emplace(id,std::move(c)).second)return D6_INTERNAL;
        *out=id;
        return D6_OK;
    }catch(...){return D6_INTERNAL;}
}
D6Status destroy(H h) noexcept{
    try{
        auto& r=worlds();std::unique_ptr<Channel> c;
        {
            std::lock_guard<std::mutex> lock(r.lock);
            auto it=r.entries.find(h);
            if(it==r.entries.end()||it->second->owner!=std::this_thread::get_id())return D6X_STALE;
            c=std::move(it->second);r.entries.erase(it);
        }
        return c->finish();
    }catch(...){return D6_INTERNAL;}
}
template<Op op,class T>D6Status set(H h,const T* d,uint32_t n){
    if(auto rc=check(d,n))return rc;
    Command cmd{};cmd.op=op;std::memcpy(cmd.bytes,d,n);
    return withWorld(h,[&](Channel& c){return c.call(cmd,nullptr,0);});
}
template<Op op,class T>D6Status get(H h,uint64_t id,T* out,uint32_t n){
    if(!out)return D6_INVALID;
    if(n!=sizeof(T))return D6_BUFFER_SIZE;
    Command cmd{};cmd.op=op;cmd.id=id;
    return withWorld(h,[&](Channel& c){return c.call(cmd,out,n);});
}
D6Status getWorld(H h,D6OWorld* d,uint32_t n){return get<GetWorld>(h,0,d,n);}
template<Op op>D6Status removeObject(H h,uint64_t id){
    Command cmd{};cmd.op=op;cmd.id=id;
    return withWorld(h,[&](Channel& c){return c.call(cmd,nullptr,0);});
}
D6Status control(H h,uint64_t id,uint32_t action,const D6Quat* pair,uint32_t count){
    if(action==D6O_SET_QUAT?(!pair||count!=2):(pair||count))return D6_INVALID;
    Command cmd{};cmd.op=Control;cmd.id=id;cmd.action=action;
    if(pair)std::memcpy(cmd.seed,pair,sizeof cmd.seed);
    return withWorld(h,[&](Channel& c){return c.call(cmd,nullptr,0);});
}
D6Status step(H h,const D6OStep* d,uint32_t n,D6OStats* out,uint32_t size){
    if(!out)return D6_INVALID;
    if(size!=sizeof(*out))return D6_BUFFER_SIZE;
    if(auto rc=check(d,n))return rc;
    Command cmd{};cmd.op=Step;std::memcpy(cmd.bytes,d,n);
    return withWorld(h,[&](Channel& c){return c.call(cmd,out,size);});
}
D6Status lastError(H h,char* out,uint32_t n){
    if(!out)return D6_INVALID;
    return withWorld(h,[&](Channel& c)->D6Status{
        if(n<=std::strlen(c.last))return D6_BUFFER_SIZE;
        std::strcpy(out,c.last);return D6_OK;
    });
}
D6Status describe(H h,const D6XRequestV2* q,uint32_t n,D6XCapabilitiesV2* out,uint32_t size){
    if(!q||!out||n!=sizeof(*q)||q->route!=D6X_ROUTE_ORIGINAL)return base.capabilities(h,q,n,out,size);
    auto copy=*q;
    copy.route=D6X_ROUTE_RAW;copy.required=0;
    D6XCapabilitiesV2 c{};
    if(auto rc=base.capabilities(h,&copy,n,&c,size))return rc;
    if(q->required>>16)return D6_INVALID;
    char path[PATH_MAX];
    if(!workerPath(path))return D6_OPEN_FAILED;
    c.route=q->route;c.backend=D6X_PGS;
    c.available|=D6X_ORIGINAL_SOLVE|D6X_TWO_PHASE|D6X_RESTART|D6X_STORED_DELTA|D6X_STEP_ROLLBACK|
        D6X_PREPARED_ROWS|D6X_SNAPSHOT|D6X_FEEDBACK;
    if(q->required&~c.available)return D6_UNSUPPORTED;
    *out=c;return D6_OK;
}
D6Status extension(H h,uint32_t id,uint32_t version,uint32_t size,void* out) noexcept{
    if(id!=D6X_EXT_ORIGINAL)return base.extension(h,id,version,size,out);
    if(!out)return D6_INVALID;
    if(version!=D6X_ABI_V2)return D6_ABI_MISMATCH;
    if(size!=sizeof(D6XOriginalV2))return D6_BUFFER_SIZE;
    D6XRequestV2 q{version,sizeof q,D6X_ROUTE_ORIGINAL,0,D6X_ORIGINAL_SOLVE,{}};
    D6XCapabilitiesV2 c{};
    if(auto rc=describe(h,&q,sizeof q,&c,sizeof c))return rc;
    const D6XOriginalV2 table{version,size,sizeof(D6OWorld),sizeof(D6OBody),sizeof(D6OJoint),
        sizeof(D6OState),sizeof(D6OResult),sizeof(D6OStep),sizeof(D6OStats),sizeof(D6OChange),sizeof(D6OConveyor),4,
        makeDefaults,create,destroy,set<Configure>,set<AddBody>,removeObject<RemoveBody>,set<Change>,get<State>,
        set<AddJoint>,removeObject<RemoveJoint>,set<Update>,control,get<Result>,step,lastError,set<Conveyor>,get<GetJoint>,getWorld,
        D6O_CONTEXT_MASK,D6PREP_MAX_ROWS};
    std::memcpy(out,&table,size);return D6_OK;
}
}
extern "C" __attribute__((visibility("default"))) D6Status d6x_query(uint32_t v,uint32_t bytes,D6XApiV2* out){
    try{
        D6XApiV2 api{};
        if(!out)return D6_INVALID;
        if(auto rc=d6x_core_query(v,bytes,&api))return rc;
        std::call_once(init,[&]{base=api;});
        api.capabilities=describe;api.extension=extension;api.message=msg;
        *out=api;return D6_OK;
    }catch(...){return D6_INTERNAL;}
}
