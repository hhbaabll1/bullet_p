// Public ABI only. Keep the single-item oracle in an independent worker.
#include <d6q/loads.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {
constexpr auto abi=D6X_ABI_V2;
constexpr uint32_t stride=sizeof(D6OChange), packet=sizeof(D6OJoint)/stride;
static_assert(packet>1,"multi-item packet boundary");
using H=D6XHandle;
unsigned checks=0, calls=0, failures=0, frames=0;
#define REQUIRE(e) do { ++checks; if(!(e)) throw std::runtime_error(#e); } while(0)
#define STATUS(e,s) do { D6Status rc_=(e); if(rc_!=(s)) std::fprintf(stderr,"line %d status %d, expected %d\n",__LINE__,int(rc_),int(s)); REQUIRE(rc_==(s)); } while(0)
#define OK(e) STATUS(e,D6_OK)
bool same(D6Vec3 a,D6Vec3 b){return a.x==b.x&&a.y==b.y&&a.z==b.z;}
bool same(D6Pose a,D6Pose b){
    return same(a.p,b.p)&&a.q.x==b.q.x&&a.q.y==b.q.y&&a.q.z==b.q.z&&a.q.w==b.q.w;
}
std::vector<D6OChange> loads(unsigned n,unsigned seq=0){
    std::vector<D6OChange> items(n);
    for(unsigned i=0;i<n;++i){
        auto& c=items[i];c.version=abi;c.size=stride;c.action=D6O_FORCE;c.id=1+i%2;
        const float v=((seq+i)%2?1.f:-1.f)*(1+(seq+i)%11)/512;
        c.linear={v,2*v,-v};c.angular={-2*v,v,3*v};
    }
    return items;
}
struct Probe{
    D6XApiV2 api{};
    D6XOriginalV2 o{};
    D6QApiV2 q{};
    H module=0,session=0,batch=0,serial=0;
    bool forceSeen=false,torqueSeen=false,feedbackSeen=false;
    ~Probe(){
        if(serial)o.destroy(serial);
        if(batch)o.destroy(batch);
        if(session)api.release(session);
        if(module)api.close(module);
    }
    void open(const char* lib){
        OK(d6x_query(abi,sizeof api,&api));
        OK(api.open(lib,std::strlen(lib),&module));
        OK(api.acquire(module,D6X_ADVANCED,&session));
        OK(api.extension(session,D6X_EXT_ORIGINAL,abi,sizeof o,&o));
        q.version=123;
        STATUS(api.extension(session,D6Q_EXT_LOADS,abi,sizeof q,nullptr),D6_INVALID);
        STATUS(api.extension(session,D6Q_EXT_LOADS,D6PREP_ABI_V1,sizeof q,&q),D6_ABI_MISMATCH);
        STATUS(api.extension(session,D6Q_EXT_LOADS,abi,sizeof q-1,&q),D6_BUFFER_SIZE);
        REQUIRE(q.version==123&&!q.apply);
        OK(api.extension(session,D6Q_EXT_LOADS,abi,sizeof q,&q));
        REQUIRE(q.version==abi&&q.size==sizeof q&&q.apply);
        D6OWorld w{};D6OBody b{};D6OJoint j{};
        OK(o.defaults(&w,sizeof w,&b,sizeof b,&j,sizeof j));
        w.flags=D6O_ISLANDS;w.position_iterations=4;w.velocity_iterations=2;
        for(H* h:{&batch,&serial}){
            OK(o.create(session,&w,sizeof w,h));
            b.group=b.mask=0;
            for(unsigned i=1;i<=3;++i){
                b.id=i;b.mass=i==3?0:1;b.flags=i==3?0:D6O_NEVER_SLEEP;
                b.inertia=i==3?D6Vec3{}:D6Vec3{1,1,1};
                OK(o.add_body(*h,&b,sizeof b));
            }
            j.id=1;j.bodies[0]=1;j.bodies[1]=2;j.options=D6O_FEEDBACK|D6O_SNAPSHOT;
            j.disable_collision=1;j.desc.axis[0].motion=D6_LOCKED;j.desc.preprocessing=D6_PRE_LEGACY;
            OK(o.add_joint(*h,&j,sizeof j));
        }
    }
    D6OState read(H h,unsigned id){
        D6OState s{};OK(o.state(h,id,&s,sizeof s));return s;
    }
    void compare(){
        for(unsigned i=1;i<=3;++i){
            auto a=read(serial,i),b=read(batch,i);
            REQUIRE(a.id==i&&b.id==i&&a.activation==b.activation);
            REQUIRE(same(a.force,b.force)&&same(a.torque,b.torque));
            REQUIRE(same(a.linear,b.linear)&&same(a.angular,b.angular));
            REQUIRE(same(a.pose,b.pose)&&same(a.interpolation,b.interpolation));
            REQUIRE(same(a.interpolation_linear,b.interpolation_linear)&&same(a.interpolation_angular,b.interpolation_angular));
            REQUIRE(a.motion_valid==b.motion_valid&&a.integrated==b.integrated&&a.motion_substep==b.motion_substep);
            REQUIRE(same(a.position_linear,b.position_linear)&&same(a.position_angular,b.position_angular));
            REQUIRE(same(a.final_linear,b.final_linear)&&same(a.final_angular,b.final_angular));
            for(int c=0;c<3;++c)REQUIRE(same(a.basis[c],b.basis[c]));
            forceSeen|=a.force.x!=0;torqueSeen|=a.torque.z!=0;
        }
    }
    void clear(){
        D6OChange c{};c.version=abi;c.size=stride;c.action=D6O_CLEAR;
        for(H h:{serial,batch})for(c.id=1;c.id<=2;++c.id)OK(o.change(h,&c,stride));
    }
    void submit(const std::vector<D6OChange>& v,unsigned prefix,D6Status expected=D6_OK){
        ++calls;
        for(unsigned i=0;i<prefix;++i)OK(o.change(serial,&v[i],stride));
        if(expected!=D6_OK){
            ++failures;
            // Non-force actions are explicitly outside the batch API.
            if(v.at(prefix).action==D6O_FORCE)STATUS(o.change(serial,&v[prefix],stride),expected);
        }else REQUIRE(prefix==v.size());
        uint32_t done=UINT32_MAX;
        STATUS(q.apply(batch,v.data(),stride,v.size(),&done),expected);
        REQUIRE(done==prefix);
        compare();
    }
    void boundaries(){
        auto one=loads(1);
        uint32_t done=1;
        OK(q.apply(batch,nullptr,stride,0,&done));REQUIRE(done==0);
        done=1;STATUS(q.apply(batch,nullptr,stride,1,&done),D6_INVALID);REQUIRE(done==0);
        STATUS(q.apply(batch,one.data(),stride,1,nullptr),D6_INVALID);
        for(auto size:{0u,stride-1,stride+1,UINT32_MAX}){
            done=1;STATUS(q.apply(batch,one.data(),size,1,&done),D6_BUFFER_SIZE);REQUIRE(done==0);
        }
        compare();
        for(unsigned n:{1u,packet-1,packet,packet+1,packet*2,packet*3+5}){
            submit(loads(n),n);clear();
        }
        // Sequential FP32 rounding at the packet boundary is observable.
        auto v=loads(packet+2);
        for(auto& c:v){c.id=1;c.linear={};c.angular={};}
        v[packet-1].linear.x=16777216.f;v[packet].linear.x=1;v[packet+1].linear.x=-16777216.f;
        submit(v,v.size());REQUIRE(read(batch,1).force.x==0);clear();
        std::printf("packet=%u boundaries=PASS\n",packet);
    }
    void errors(){
        for(unsigned pos:{0u,packet-1,packet,packet+1,packet*2+2}){
            auto bad=[&](auto mutate,D6Status rc){
                auto v=loads(packet*2+3);mutate(v[pos]);submit(v,pos,rc);clear();
            };
            bad([](D6OChange& c){c.version=D6PREP_ABI_V1;},D6_ABI_MISMATCH);
            bad([](D6OChange& c){--c.size;},D6_BUFFER_SIZE);
            bad([](D6OChange& c){c.id=99;},D6O_NO_BODY);
            bad([](D6OChange& c){c.id=3;},D6_INVALID);
            bad([](D6OChange& c){c.reserved=1;},D6_INVALID);
            bad([](D6OChange& c){c.action=D6O_IMPULSE;},D6_INVALID);
            bad([](D6OChange& c){c.linear.z=std::numeric_limits<float>::quiet_NaN();},D6_INVALID);
            bad([](D6OChange& c){c.angular.x=std::numeric_limits<float>::infinity();},D6_INVALID);
        }
        auto v=loads(3);
        v[0].id=v[1].id=1;
        v[0].angular.z=v[1].angular.z=std::numeric_limits<float>::max();
        submit(v,1,D6_INVALID);clear();
        std::printf("rejected_prefix_cases=%u PASS\n",failures);
    }
    D6OResult step(H h){
        D6OStep f{abi,sizeof f,1.f/128,1.f/128,1,0};D6OStats s{};
        OK(o.step(h,&f,sizeof f,&s,sizeof s));
        REQUIRE(s.completed==1&&s.total==frames&&s.position_phases==1&&s.velocity_phases==1&&!s.manifolds);
        D6OResult r{};OK(o.result(h,1,&r,sizeof r));
        REQUIRE(r.rows_valid&&r.source_count==1&&r.count==1&&r.source[0].kind==D6_ROW_LINEAR_LOCK&&!r.broken);
        REQUIRE(r.feedback_valid&&r.feedback.substep==frames&&r.snapshot_valid&&r.snapshot_substep==frames);
        return r;
    }
    void continuous(){
        while(frames<128){
            ++frames;
            const unsigned n=packet*2+frames%7+1;
            submit(loads(n,frames),n);
            auto a=step(serial),b=step(batch);
            REQUIRE(same(a.feedback.force,b.feedback.force)&&same(a.feedback.torque,b.feedback.torque));
            REQUIRE(a.source_position[0]==b.source_position[0]&&a.source_velocity[0]==b.source_velocity[0]);
            REQUIRE(a.diag[0].position_impulse==b.diag[0].position_impulse&&a.diag[0].velocity_impulse==b.diag[0].velocity_impulse);
            feedbackSeen|=a.feedback.force.x!=0;
            compare();
        }
        REQUIRE(forceSeen&&torqueSeen&&feedbackSeen);
        std::printf("serial_vs_batch_frames=%u PASS\n",frames);
    }
    void close(){
        auto stale=batch;OK(o.destroy(batch));batch=0;
        auto v=loads(1);uint32_t done=1;
        STATUS(q.apply(stale,v.data(),stride,1,&done),D6X_STALE);REQUIRE(done==0);
        OK(o.destroy(serial));serial=0;
        OK(api.release(session));session=0;OK(api.close(module));module=0;
        OK(api.can_unload());
    }
};
}
int main(int argc,char** argv)try{
    if(argc!=2)return 2;
    Probe t;t.open(argv[1]);t.boundaries();t.errors();t.continuous();t.close();
    std::printf("PASS checks=%u submissions=%u\n",checks,calls);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"ipctest failed at submission=%u frame=%u: %s\n",calls,frames,e.what());return 1;
}
