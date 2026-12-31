// Direct inclusion reuses the immutable upstream Scene, seed counters and checksum.
// Only the main function is renamed. The other two modes link the host ABI alone.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <sys/resource.h>
#ifdef ORIGINAL_DIRECT
#define main upstream_benchmark_main
#include "examples/PgsBenchmark.cpp"
#undef main
#else
#include <d6t/host.h>
#include <d6x/host.hpp>
#include <d6x/original.h>
#ifdef D6_USE_LOAD_BATCH
#include <d6q/loads.h>
#endif
#include <btBulletDynamicsCommon.h>
#include <dlfcn.h>
#endif
namespace fixed {
using Time=std::chrono::steady_clock;
constexpr float dt=1.f/128;
#define REQUIRE_FP(x) do{if(!(x)) throw std::runtime_error(std::string(#x)+" at "+std::to_string(__LINE__));}while(0)
#define SUCCESS(x) do{auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::string(#x)+" status "+std::to_string(rc_)+" at "+std::to_string(__LINE__));}while(0)
struct Case{int n,chain,mixed,scaled,mode;};
struct Record {
    int ready=0,p=0,v=0,nz=0;
    std::vector<double> data;
    void put(double x){REQUIRE_FP(std::isfinite(x));data.push_back(x);}
    void state(btVector3 pos,btVector3 vel,btVector3 omega,btQuaternion q){
        REQUIRE_FP(std::abs(double(q.length2())-1)<1.e-4);
        for(int k=0;k<3;++k){put(pos[k]);put(vel[k]);put(omega[k]);}
        for(int k=0;k<4;++k)put(q[k]);
    }
    void impulse(double x,double y,double lo,double hi){
        REQUIRE_FP(lo<=x && x<=hi && lo<=y && y<=hi);
        put(x);put(y);
    }
    uint64_t hash()const{
        uint64_t out=14695981039346656037ULL;
        for(double d:data){const float x=float(d);uint32_t bits;std::memcpy(&bits,&x,4);out^=bits;out*=1099511628211ULL;}
        return out;
    }
};
struct Runtime {
#ifndef ORIGINAL_DIRECT
    using H=D6XHandle;
    bool ipc=false;
    void* lib=nullptr;
    D6XApiV2 api{};
    H module=0,session=0;
    D6XOriginalV2 o{};
#ifdef D6_USE_LOAD_BATCH
    D6QApiV2 loads{};
#endif
    D6XHostV2 h{};
    D6KHostV2 k{};
    D6CHostV2 cache{};
    D6THostV2 phases{};
    void init(const char* provider,const char* path,bool use){
        ipc=use;
        D6XQueryFn q=d6x_host_query;
        if(ipc){
            lib=dlopen(path,RTLD_LOCAL|RTLD_NOW);
            if(!lib)throw std::runtime_error(dlerror());
            q=reinterpret_cast<D6XQueryFn>(dlsym(lib,D6X_ENTRY));REQUIRE_FP(q);
        }
        SUCCESS(q(D6X_ABI_V2,sizeof api,&api));
        SUCCESS(api.open(provider,std::strlen(provider),&module));
        SUCCESS(api.acquire(module,D6X_ADVANCED,&session));
        if(ipc){
            SUCCESS(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
#ifdef D6_USE_LOAD_BATCH
            SUCCESS(api.extension(session,D6Q_EXT_LOADS,D6X_ABI_V2,sizeof loads,&loads));
#endif
            REQUIRE_FP(o.scalar_bytes==4 && sizeof(btScalar)==4);
        }else{
            SUCCESS(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
            SUCCESS(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
            SUCCESS(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
            SUCCESS(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
            REQUIRE_FP(phases.scalar_bytes==sizeof(btScalar));
        }
    }
    void finish(){
        SUCCESS(api.release(session));SUCCESS(api.close(module));SUCCESS(api.can_unload());
        if(lib)REQUIRE_FP(!dlclose(lib));
    }
#else
    void init(const char*,const char*,bool){}
    void finish(){}
#endif
};
#ifdef ORIGINAL_DIRECT
struct Run {
    Scene scene;
    Run(Runtime&,Case z):scene(z.n,z.chain,z.mixed,z.scaled,z.mode){}
    void step(){scene.step();}
    void read(Record& r){
        auto s=scene.collect();
        r.ready=s.ready;r.p=s.positionRows;r.v=s.velocityRows;r.nz=s.nonzeroRows;
        for(const auto& b:scene.bodies)r.state(b->getCenterOfMassPosition(),b->getLinearVelocity(),b->getAngularVelocity(),b->getOrientation());
        for(const auto& j:scene.joints)for(int i=0;i<6;++i){
            const auto& x=j->diagnostics[i];
            r.impulse(x.positionImpulse,x.velocityImpulse,x.lower,x.upper);
        }
        REQUIRE_FP(digest(scene)==r.hash());
    }
    void close(){}
};
#else
using H=D6XHandle;
btVector3 vec(D6Vec3 a){return {a.x,a.y,a.z};}
struct Run {
    Runtime& a;Case z;H w=0;
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatch{&cfg};
    btDbvtBroadphase broad;
    btBoxShape shape{btVector3(.1f,.1f,.1f)};
    std::vector<std::unique_ptr<btRigidBody>> bodies;
    std::unique_ptr<d6x::World> host;
    std::vector<H> ids,joints;
    D6TOptionsV2 opt{D6T_ABI_V2,sizeof opt,4,1,0,0};
    D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,dt};
    D6OStep originalStep{D6X_ABI_V2,sizeof originalStep,dt,dt,0,0};
    D6OStats stats{};
    Run(Runtime& api,Case v):a(api),z(v) {
        D6OWorld d{};D6OBody b{};D6OJoint j{};
        if(a.ipc){
            SUCCESS(a.o.defaults(&d,sizeof d,&b,sizeof b,&j,sizeof j));
            d.position_iterations=4;d.velocity_iterations=1;d.flags=D6O_ISLANDS;
            if(z.mode)d.flags|=D6O_MOVING|D6O_MOVING_MIXED|D6O_MIXED|(z.scaled?unsigned(D6O_SCALED):0u);
            if(z.mode>=2)d.flags|=D6O_WARM;
            if(z.mode==3)d.flags|=D6O_RESTART;
            SUCCESS(a.o.create(a.session,&d,sizeof d,&w));
        }else{
            D6InputV1 p{};SUCCESS(a.api.defaults(a.session,&p,sizeof p));
            j.desc=p.desc;
            host.reset(new d6x::World(&dispatch,&broad,&cfg));
            SUCCESS(host->bind(w));host->setGravity(btVector3(0,0,0));
            auto& info=host->getSolverInfo();
            info.m_splitImpulse=false;info.m_solverMode=SOLVER_SIMD;info.m_numIterations=5;
            info.m_leastSquaresResidualThreshold=-1;
            if(z.mode>=2)opt.flags|=D6T_WARM;
            if(z.mode==3)opt.flags|=D6T_RESTART;
            if(z.scaled && z.mode)opt.flags|=D6T_ALLOW_SCALED;
        }
        for(int i=0;i<=z.n;++i){
            b.id=i+1;b.shape=D6O_BOX;b.dimensions={.1f,.1f,.1f};b.flags=D6O_NEVER_SLEEP;
            b.gyro=0;b.group=b.mask=0;b.mass=i?1.f+(i%3):0;
            b.inertia={b.mass,2*b.mass,4*b.mass};b.pose.p.x=float(i);
            if(i){b.linear={.05f,.01f*(i%3),-.025f};b.angular={.01f,.02f,-.015f};}
            H id=b.id;
            if(a.ipc)SUCCESS(a.o.add_body(w,&b,sizeof b));
            else{
                bodies.emplace_back(new btRigidBody(b.mass,nullptr,&shape,vec(b.inertia)));
                auto& body=*bodies.back();
                body.setFlags(0);body.setActivationState(DISABLE_DEACTIVATION);
                auto tr=btTransform::getIdentity();tr.setOrigin(vec(b.pose.p));
                body.setCenterOfMassTransform(tr);body.setInterpolationWorldTransform(tr);
                body.setLinearVelocity(vec(b.linear));body.setAngularVelocity(vec(b.angular));
                host->addRigidBody(&body,0,0);SUCCESS(host->track(body,id));
            }
            ids.push_back(id);
        }
        for(int i=0;i<z.n;++i){
            auto& p=j.desc;
            p.preprocessing=z.mixed?D6_PRE_IMPROVED_SLERP:D6_PRE_LEGACY;
            p.frame[0].p={z.chain?1.f:float(i+1),.1f,-.15f};
            p.frame[1].p={0,.1f,-.15f};
            p.limits_are_forces=1;
            for(auto& axis:p.axis)axis.drive={5,1.5f,1,0,0};
            p.angular_config=D6_SLERP;p.slerp={2,.75f,1,0,0};
            if(z.scaled)p.mass_scale={.5f,1.25f,2,.75f};
            j.id=1001+i;j.bodies[0]=ids[z.chain?i:0];j.bodies[1]=ids[i+1];
            H id=j.id;
            if(a.ipc){
                j.options=z.mode?D6O_CACHE:0;j.disable_collision=1;
                SUCCESS(a.o.add_joint(w,&j,sizeof j));
            }else{
                D6XJointV2 h{};h.version=D6X_ABI_V2;h.size=sizeof h;h.backend=D6X_PGS;
                h.id=j.id;h.desc=p;h.bodies[0]=j.bodies[0];h.bodies[1]=j.bodies[1];
                h.actor_in_com[0]=h.actor_in_com[1]=d6::identityPose();
                h.frame_space[0]=h.frame_space[1]=D6X_FRAME_COM;
                SUCCESS(a.k.create(a.session,w,&h,sizeof h,0,&id));
                if(z.mode){
                    D6COptionsV2 c{D6C_ABI_V2,sizeof c,z.mode>=2?7u:3u,
                        D6_REUSE_ALLOW_MOVING|D6_REUSE_ALLOW_MIXED|D6_REUSE_ALLOW_MOVING_MIXED};
                    if(z.scaled)c.reuse_flags|=D6_REUSE_ALLOW_SCALED;
                    SUCCESS(a.cache.configure(w,id,&c,sizeof c));
                }
            }
            joints.push_back(id);
        }
    }
    void step(){
#ifdef D6_USE_LOAD_BATCH
        D6OChange changes[128];
#endif
        for(int i=1;i<=z.n;++i){
            const D6Vec3 f{.005f*(1+i%3),-.01f,.0075f},t{.0025f,-.00125f,.001f};
            if(a.ipc){
                D6OChange c{};c.version=D6X_ABI_V2;c.size=sizeof c;
                c.id=ids[i];c.action=D6O_FORCE;c.linear=f;c.angular=t;
#ifdef D6_USE_LOAD_BATCH
                changes[i-1]=c;
#else
                SUCCESS(a.o.change(w,&c,sizeof c));
#endif
            }else {bodies[i]->applyCentralForce(vec(f));bodies[i]->applyTorque(vec(t));}
        }
        if(a.ipc){
#ifdef D6_USE_LOAD_BATCH
            uint32_t done=0;
            SUCCESS(a.loads.apply(w,changes,sizeof(D6OChange),uint32_t(z.n),&done));
            REQUIRE_FP(done==unsigned(z.n));
#endif
            SUCCESS(a.o.step(w,&originalStep,sizeof originalStep,&stats,sizeof stats));
        }else SUCCESS(a.phases.step(w,&opt,sizeof opt,&tick,sizeof tick));
    }
    template<class P>void count(const P& p,Record& r){
        REQUIRE_FP(int(p.capture)==D6_REUSE_READY);
        if(int(p.admission)==D6_REUSE_READY)++r.ready;
        for(unsigned i=0;i<6;++i){
            if(p.position_seed_rows&(1u<<i)){++r.p;r.nz+=p.candidate.position[i]!=0;}
            if(p.velocity_seed_rows&(1u<<i)){++r.v;r.nz+=p.candidate.velocity[i]!=0;}
        }
    }
    void read(Record& r){
        if(a.ipc){
            REQUIRE_FP(stats.completed==1 && !stats.contacts);
            for(H id:ids){
                D6OState s{};
                SUCCESS(a.o.state(w,id,&s,sizeof s));
                const auto& q=s.pose.q;
                r.state(vec(s.pose.p),vec(s.linear),vec(s.angular),btQuaternion(q.x,q.y,q.z,q.w));
            }
            for(H id:joints){
                D6OResult x{};SUCCESS(a.o.result(w,id,&x,sizeof x));
                REQUIRE_FP(x.rows_valid && x.count==6);
                for(int i=0;i<6;++i){
                    const auto& t=x.diag[i];r.impulse(t.position_impulse,t.velocity_impulse,t.lower,t.upper);
                }
                if(z.mode){REQUIRE_FP(x.cache_valid);count(x,r);}
            }
        }else{
            REQUIRE_FP(host->lastStatus()==D6_OK && !dispatch.getNumManifolds() && !host->getTgsPreparedRowCount());
            for(auto& b:bodies)r.state(b->getCenterOfMassPosition(),b->getLinearVelocity(),b->getAngularVelocity(),b->getOrientation());
            for(H id:joints){
                D6TTraceV2 x{};
                SUCCESS(a.phases.read(w,id,&x,sizeof x));
                REQUIRE_FP(x.count==6 && x.position_iterations==4 && x.velocity_iterations==1);
                for(int i=0;i<6;++i){
                    const auto& t=x.rows[i];r.impulse(t.position_total,t.velocity_total,t.lower,t.upper);
                }
                if(z.mode){
                    D6CReportV2 p{};SUCCESS(a.cache.report(w,id,&p,sizeof p));
                    REQUIRE_FP(p.position_seed_rows==x.position_seed_rows && p.velocity_seed_rows==x.velocity_seed_rows);
                    count(p,r);
                }
            }
        }
    }
    void close(){
        if(a.ipc){SUCCESS(a.o.destroy(w));return;}
        for(H j:joints)SUCCESS(a.h.destroy(w,j));
        for(int i=z.n;i>=0;--i){SUCCESS(host->untrack(ids[i]));host->removeRigidBody(bodies[i].get());}
        SUCCESS(host->unbind());host.reset();
    }
};
#endif
void benchmark(Case z,Runtime& r,int samples,const char* output){
    FILE* f=std::fopen(output,"wb");REQUIRE_FP(f);
    std::printf("sample,frame,step_ns,ready,pseeds,vseeds,nonzero,digest\n");
    uint64_t reference=0;
    for(int sample=0;sample<samples;++sample){
        Run world(r,z);
        for(int frame=0;frame<40;++frame){
            const auto begin=Time::now();
            world.step();
            const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(Time::now()-begin).count();
            Record x;
            x.data.reserve(25*z.n+13);world.read(x);
            REQUIRE_FP(x.data.size()==size_t(25*z.n+13));
            REQUIRE_FP(frame || (!x.p && !x.v && !x.nz));
            REQUIRE_FP(z.mode>=2 || (!x.p && !x.v && !x.nz));
            REQUIRE_FP(z.mode==3 || !x.v);
            if(!sample)REQUIRE_FP(std::fwrite(x.data.data(),8,x.data.size(),f)==x.data.size());
            const auto value=x.hash();
            if(frame==39){
                if(!sample)reference=value;
                else REQUIRE_FP(value==reference);
            }
            std::printf("%d,%d,%lld,%d,%d,%d,%d,%016llx\n",sample,frame+1,(long long)ns,x.ready,x.p,x.v,x.nz,(unsigned long long)value);
        }
        world.close();
    }
    REQUIRE_FP(!std::fclose(f));
}
}
int main(int argc,char** argv)try{
    using namespace fixed;
    REQUIRE_FP(argc==11);
    Case z{std::atoi(argv[4]),std::atoi(argv[5]),std::atoi(argv[6]),std::atoi(argv[7]),std::atoi(argv[8])};
    REQUIRE_FP(z.n>=1 && z.n<=128);
    Runtime r;
    r.init(argv[2],argv[3],std::atoi(argv[1])!=0);
    benchmark(z,r,std::atoi(argv[9]),argv[10]);
    r.finish();
    rusage self{},other{};getrusage(RUSAGE_SELF,&self);getrusage(RUSAGE_CHILDREN,&other);
    std::fprintf(stderr,"RSS_KiB self=%ld child=%ld\n",self.ru_maxrss,other.ru_maxrss);
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"fixed: %s\n",e.what());return 1;}
