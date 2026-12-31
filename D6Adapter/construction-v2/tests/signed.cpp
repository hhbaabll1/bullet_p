// Public source-object mode under both host precision builds.
#include <d6x/host.hpp>
#include <d6b/host.h>
#include <btBulletDynamicsCommon.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <limits>
using Handle=D6XHandle;
static D6XApiV2 api{};
static D6XHostV2 host{};
static D6BHostV2 ext{};
static Handle session;
static unsigned recordNo=0;
#define REQUIRE(x) do{if(!(x)){std::fprintf(stderr,"signed record=%u line=%d %s\n",recordNo,__LINE__,#x);std::exit(1);}}while(0)
#define OK(x) REQUIRE((x)==D6_OK)
template<class T> static bool same(const T& a,const T& b){return std::memcmp(&a,&b,sizeof(T))==0;}
const btVector3 zero(0,0,0),unit(1,1,1);
const D6Quat I{0,0,0,1};
struct Scene {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    btSphereShape shape{.1f};
    btRigidBody a{1,nullptr,&shape,unit},b{1,nullptr,&shape,unit},c{1,nullptr,&shape,unit};
    d6x::World world{&dispatcher,&broad,&cfg};
    Handle w=0,j=0,ids[3]={};
    D6XJointV2 input{};
    Scene(int route){
        world.setGravity(zero);world.setTgsIterations(2,1);OK(world.bind(w));
        int i=0;for(auto* body:{&a,&b,&c}){
            world.addRigidBody(body,1,0);OK(world.track(*body,ids[i++]));
            body->setActivationState(DISABLE_DEACTIVATION);
        }
        D6InputV1 defaults;
        OK(api.defaults(session,&defaults,sizeof defaults));
        input.version=D6X_ABI_V2;input.size=sizeof input;input.desc=defaults.desc;
        input.id=9901;input.backend=route;
        for(int k=0;k<2;++k){
            input.bodies[k]=ids[k];
            input.frame_space[k]=D6X_FRAME_COM;
            input.actor_in_com[k]=d6::identityPose();
        }
        input.desc.axis[0].drive={0,128,8,0,1};
        input.desc.axis[0].target_velocity=8;
    }
    D6XJointV2 get(){D6XJointV2 d{};OK(host.get(w,j,&d,sizeof d));return d;}
    D6XJointInfoV2 info(){D6XJointInfoV2 d{};OK(host.info(w,j,&d,sizeof d));return d;}
    D6BSampleV2 sample(unsigned which=D6X_PREVIEW){
        D6BSampleV2 x{};OK(ext.sample(w,j,which,&x,sizeof x));
        D6BatchV1 raw;OK(api.prepare(session,&x.input,sizeof x.input,&raw,sizeof raw,20));
        REQUIRE(same(raw,x.batch));return x;
    }
    int advance(){D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,1./128};return host.step(w,&step,sizeof step);}
    void rejected(){
        D6BSampleV2 x{};x.revision=54;const auto untouched=x;
        REQUIRE(ext.sample(w,j,D6X_PREVIEW,&x,sizeof x)!=D6_OK && same(x,untouched));
    }
    D6BPairV2 pair(){D6BPairV2 p{};OK(ext.get_pair(w,j,&p,sizeof p));return p;}
    void absent(){
        D6BPairV2 p{};p.size=21;auto old=p;
        REQUIRE(ext.get_pair(w,j,&p,sizeof p)!=D6_OK && same(p,old));
    }
    ~Scene(){
        if(j)OK(host.destroy(w,j));
        for(auto* body:{&a,&b,&c})world.removeRigidBody(body);
        OK(world.unbind());
    }
};
static D6Quat rot(float degrees){
    const float half=degrees*float(SIMD_PI)/360;
    return {std::sin(half),0,0,std::cos(half)};
}
static void pose(btRigidBody& b,D6Quat q,int sign=1) {
    b.setCenterOfMassPose(zero,{sign*q.x,sign*q.y,sign*q.z,sign*q.w});
    b.setLinearVelocity(zero);b.setAngularVelocity(zero);
}
static float dot(D6Quat a,D6Quat b){return a.x*b.x+a.y*b.y+a.z*b.z+a.w*b.w;}
static void extended(int backend,const char* trace){
    auto* f=std::fopen(trace,"rb");REQUIRE(f);
    float maxDelta=0;
    Scene s(backend);auto d=s.input;
    d.desc.extended_limits=1;d.desc.angular_limited=1;d.desc.twist_lower=-6;d.desc.twist_upper=6;
    OK(ext.create_source(session,s.w,&d,sizeof d,&s.j));
    s.absent();s.rejected();REQUIRE(s.advance()!=D6_OK);
    D6BPairV2 p{D6X_ABI_V2,sizeof p,{I,I}};
    D6BPairV2 wrong=p;wrong.body[1]=rot(9);
    REQUIRE(ext.set_pair(s.w,s.j,&wrong,sizeof wrong)!=D6_OK);s.absent();
    REQUIRE(ext.seed_relative(s.w,s.j,&I,sizeof I)==D6_UNSUPPORTED);
    OK(ext.set_pair(s.w,s.j,&p,sizeof p));
    auto before=s.info();
    wrong.body[1]={0,0,0,.995f};
    REQUIRE(ext.set_pair(s.w,s.j,&wrong,sizeof wrong)!=D6_OK && same(before,s.info()));
    OK(s.advance());
    // An uncommitted preview must not pull a half-turn onto the other sheet.
    pose(s.a,rot(95));pose(s.b,rot(-95));
    s.sample();
    pose(s.a,{1,0,0,0});
    s.absent();s.rejected();REQUIRE(s.advance()!=D6_OK);
    for(int deg:{120,170,190,270,310}){
        auto qa=rot(float(deg)),qb=rot(float(-deg));
        pose(s.a,qa,deg==190?-1:1);pose(s.b,qb,deg==270?-1:1);
        auto state=s.pair();REQUIRE(dot(state.body[0],qa)>.99999f && dot(state.body[1],qb)>.99999f);
        float source[8],now[8];
        REQUIRE(std::fread(source,sizeof source,1,f)==1);
        std::memcpy(now,state.body,sizeof now);
        for(int i=0;i<8;i++){
            const float err=std::abs(source[i]-now[i]);REQUIRE(err<=5e-7f);
            if(err>maxDelta)maxDelta=err;
        }
        auto x=s.sample();REQUIRE(same(x.input.body[0].q,state.body[0]) && same(x.input.body[1].q,state.body[1]));
        OK(s.advance());auto y=s.sample(D6X_LAST_BATCH);
        REQUIRE(same(x.input,y.input)&&same(x.batch,y.batch));
        if(deg==170){
            auto change=s.get();change.desc.frame[1].q=rot(15);
            OK(host.update(s.w,s.j,&change,sizeof change));
            OK(host.reroute(s.w,s.j,backend==D6X_TGS?D6X_PGS:D6X_TGS));
        }
    }
    OK(host.control(s.w,s.j,D6X_CLEAR_CONTINUITY));s.absent();s.rejected();
    pose(s.a,I);pose(s.b,I);
    p.body[0].w=-1;OK(ext.set_pair(s.w,s.j,&p,sizeof p));REQUIRE(s.sample().input.body[0].q.w<0);
    auto next=s.get();next.bodies[1]=s.ids[2];OK(host.rebind(s.w,s.j,&next,sizeof next));
    s.absent();s.rejected();OK(ext.set_pair(s.w,s.j,&p,sizeof p));
    next=s.get();next.desc.extended_limits=0;OK(host.update(s.w,s.j,&next,sizeof next));
    REQUIRE(ext.set_pair(s.w,s.j,&p,sizeof p)!=D6_OK);
    next.desc.extended_limits=1;OK(host.update(s.w,s.j,&next,sizeof next));s.absent();s.rejected();
    OK(host.destroy(s.w,s.j));s.j=0;
    OK(host.create(session,s.w,&d,sizeof d,&s.j));
    REQUIRE(ext.set_pair(s.w,s.j,&p,sizeof p)!=D6_OK);
    D6Quat negative{0,0,0,-1};
    OK(ext.seed_relative(s.w,s.j,&negative,sizeof negative));REQUIRE(s.sample().input.body[1].q.w<0);
    REQUIRE(std::fgetc(f)==EOF);std::fclose(f);
    std::printf("PASS explicit signed COM pair backend=%d original_max_abs=%.9g independent half-turn reject retry clear rebind relative\n",backend,maxDelta);
}
struct Record {uint32_t slot,accepted;D6Quat raw,norm[3];};
static_assert(sizeof(Record)==72,"wire");
static void setters(int backend,const char* values,const char* rows){
    Scene s(backend);auto d=s.input;
    OK(ext.create_source(session,s.w,&d,sizeof d,&s.j));
    auto* f=std::fopen(values,"rb");auto* r=std::fopen(rows,"rb");REQUIRE(f && r);
    unsigned counts[3][2]={},n=0,denied=0;
    Record v{};
    while(std::fread(&v,sizeof v,1,f)){
        recordNo=++n;
        REQUIRE(v.slot<3&&v.accepted<2);
        ++counts[v.slot][v.accepted];
        auto submitted=d;
        if(v.slot<2)submitted.desc.frame[v.slot].q=v.raw;
        else submitted.desc.angular_target=v.raw;
        const auto info=s.info();
        auto code=host.update(s.w,s.j,&submitted,sizeof submitted);
        REQUIRE((code==D6_OK)==bool(v.accepted));
        if(!v.accepted){++denied;REQUIRE(same(s.info(),info));}
        const auto actual=s.get();
        REQUIRE(same(actual.desc.frame[0].q,v.norm[0]) && same(actual.desc.frame[1].q,v.norm[1]) && same(actual.desc.angular_target,v.norm[2]));
        auto x=s.sample();REQUIRE(x.batch.count==1);
        uint32_t expected[22]={};
        REQUIRE(std::fread(expected,sizeof expected,1,r)==1);
        const auto& row=x.batch.rows[0];
        REQUIRE(row.kind==expected[0] && uint32_t(row.axis)==expected[1] &&
                row.flags==expected[2] && row.solve_hint==expected[3]);
        REQUIRE(!std::memcmp(&row.linear0,expected+4,18*sizeof(float)));
    }
    for(auto& c:counts)REQUIRE(c[0] && c[1]);
    REQUIRE(std::feof(f) && std::fgetc(r)==EOF && n>10);std::fclose(f);std::fclose(r);
    OK(host.destroy(s.w,s.j));s.j=0;
    d.desc.frame[0].q.w=.995f;
    REQUIRE(host.create(session,s.w,&d,sizeof d,&s.j)!=D6_OK && !s.j);
    OK(ext.create_source(session,s.w,&d,sizeof d,&s.j));
    REQUIRE(s.get().desc.frame[0].q.w==1);
    std::printf("PASS source setter backend=%d inputs=%u rejected=%u source_fields=%u differences=0\n",backend,n,denied,n*22);
}
int main(int argc,char** argv){
    REQUIRE(argc==5);
    D6XHandle m=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));OK(api.open(argv[1],std::strlen(argv[1]),&m));
    OK(api.acquire(m,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6B_EXT_HOST,D6X_ABI_V2,sizeof ext,&ext));
    REQUIRE(api.extension(session,D6B_EXT_HOST,D6X_ABI_V2,sizeof ext-1,&ext)==D6_BUFFER_SIZE);
    for(int b:{D6X_PGS,D6X_TGS}){extended(b,argv[4]);setters(b,argv[2],argv[3]);}
    OK(api.release(session));OK(api.close(m));OK(api.can_unload());
}
