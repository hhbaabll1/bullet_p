// Compile twice with each installation. The plain executable records timings
// against the real plugin. A second (-DD6_PERF_ALLOC) executable counts only,
// using a D6_PERF_FORWARD shared object built from this file as the last arg.
// perf_adapter /absolute/libD6Prep.so --bench [absolute/forward.so]
#include <d6adapter/advanced.h>
#include <cstdint>

#ifdef D6_PERF_FORWARD
// This single-threaded proxy is loaded only into the diagnostic process.
// Preserve the provider's opt-in reuse contract and all policy functions.
namespace {
D6PrepApiV1 source;
D6PolicyApiV1 policy;
bool pure;
unsigned long long invocations;
D6Status forward(const D6InputV1* in,uint32_t n,D6BatchV1* out,uint32_t m,uint32_t cap) {
    ++invocations;
    return source.prepare(in,n,out,m,cap);
}
}
extern "C" void d6perf_bind(const D6PrepApiV1* api,const D6PolicyApiV1* ext,int opt) {
    source=*api; policy=*ext; pure=opt!=0;
}
extern "C" unsigned long long d6perf_calls() { return invocations; }
extern "C" D6PrepareFn d6pure_query(uint32_t version) {
    return pure && version==source.version?forward:nullptr;
}
extern "C" D6Status d6prep_query(uint32_t version,uint32_t size,D6PrepApiV1* out) {
    if (!out || version!=source.version || size!=sizeof(source)) return D6_ABI_MISMATCH;
    *out=source;
    out->prepare=forward;
    return D6_OK;
}
extern "C" D6Status d6policy_query(uint32_t version,uint32_t size,D6PolicyApiV1* out) {
    if (!out || version!=policy.version || size!=sizeof(policy)) return D6_ABI_MISMATCH;
    *out=policy;
    return D6_OK;
}
#else
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <memory>
#include <new>
#include <stdexcept>
#include <vector>

namespace {
using U=unsigned long long;
struct Counters {
    U news=0,newBytes=0,aligned=0,alignedBytes=0;
    long long provider=-1;
};
Counters totals;
#ifdef D6_PERF_ALLOC
bool active=false;
U (*countCalls)()=nullptr;
#ifdef D6_PERF_SITES
// No observer in the installation or timed binary. The caller PC of each
// aligned request can be resolved against the test executable's own map.
struct Site { std::uintptr_t pc; U calls,bytes; };
Site sites[1024];
unsigned used=0;
U lookups=0;
#endif
// Count standard new/new[] and the Bullet allocator's raw backing store
// separately. This is an allocation-event count, not live memory or RSS.
void* allocate(std::size_t n) {
    if (active) { ++totals.news; totals.newBytes+=n; }
    if (void* p=std::malloc(n?n:1)) return p;
    throw std::bad_alloc();
}
void* backing(std::size_t n) {
    if (active) { ++totals.aligned; totals.alignedBytes+=n; }
    return std::malloc(n);
}
#endif
}
#ifdef D6_PERF_SITES
extern "C" void* __real__Z22btAlignedAllocInternalmi(std::size_t,int);
extern "C" void* __wrap__Z22btAlignedAllocInternalmi(std::size_t n,int alignment) {
    if (active) {
        const auto pc=reinterpret_cast<std::uintptr_t>(__builtin_return_address(0));
        unsigned i=0;
        while (i<used && sites[i].pc!=pc) ++i;
        if (i==used) {
            if (i==1024) std::abort();
            sites[used++]={pc,0,0};
        }
        ++sites[i].calls; sites[i].bytes+=n;
    }
    return __real__Z22btAlignedAllocInternalmi(n,alignment);
}
extern "C" btConstraintSolverBackend __real__ZNK23btPhysXTgsDynamicsWorld20getConstraintBackendEPK17btTypedConstraint(
    const btPhysXTgsDynamicsWorld*,const btTypedConstraint*);
extern "C" btConstraintSolverBackend __wrap__ZNK23btPhysXTgsDynamicsWorld20getConstraintBackendEPK17btTypedConstraint(
    const btPhysXTgsDynamicsWorld* world,const btTypedConstraint* joint) {
    if (active) ++lookups;
    return __real__ZNK23btPhysXTgsDynamicsWorld20getConstraintBackendEPK17btTypedConstraint(world,joint);
}
#endif
#ifdef D6_PERF_ALLOC
__attribute__((noinline)) void* operator new(std::size_t n) { return allocate(n); }
__attribute__((noinline)) void* operator new[](std::size_t n) { return allocate(n); }
__attribute__((noinline)) void operator delete(void* p) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete[](void* p) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete(void* p,std::size_t) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete[](void* p,std::size_t) noexcept { std::free(p); }
#endif

namespace {
using namespace d6;
constexpr int reps=5;
const btScalar dt=btScalar(1)/128;
void require(bool ok,const char* why) { if (!ok) throw std::runtime_error(why); }
void ok(D6Status rc) { if (rc!=D6_OK) throw std::runtime_error(statusMessage(rc)); }

struct Library {
    void* h;
    explicit Library(const char* path) : h(dlopen(path,RTLD_NOW|RTLD_LOCAL)) {
        if (!h) throw std::runtime_error(dlerror());
    }
    ~Library() { dlclose(h); }
    template<class T> T sym(const char* name) {
        const auto f=reinterpret_cast<T>(dlsym(h,name));
        require(f!=nullptr,name);
        return f;
    }
    D6PrepApiV1 api() {
        D6PrepApiV1 v={};
        ok(sym<D6QueryFn>(D6PREP_ENTRY)(D6PREP_ABI_V1,sizeof(v),&v));
        return v;
    }
};
struct Signature {
    U hash=14695981039346656037ull,prepared=0;
    unsigned seeded=0;
    double vx=0;
    void add(double value) {
        require(std::isfinite(value),"nonfinite result");
        U bits;
        static_assert(sizeof(bits)==sizeof(value),"requires binary64");
        std::memcpy(&bits,&value,sizeof(bits));
        hash=(hash^bits)*1099511628211ull;
    }
    void raw(const D6BatchV1& batch) {
        require(batch.count==3,"expected three raw rows");
        add(batch.anchor[1].x);
        for (unsigned i=0;i<batch.count;++i) {
            const auto& row=batch.rows[i];
            add(row.axis); add(row.flags); add(row.kind);
            add(row.geometric_error); add(row.velocity_target); add(row.max_impulse);
        }
    }
};

// Observe after each sample. Warmup, diagnostics, scene creation and teardown
// are outside both the timer and allocation counters.
template<typename Operation,typename Observe>
void measure(const char* name,int n,int warmup,int frames,Operation op,Observe observe) {
    for (int i=0;i<warmup;++i) op();
    Signature sig;
#ifdef D6_PERF_SITES
    used=0; lookups=0;
#endif
    double times[reps];
    totals=Counters{};
#ifdef D6_PERF_ALLOC
    totals.provider=0;
#endif
    for (int s=0;s<reps;++s) {
#ifdef D6_PERF_ALLOC
        const auto before=countCalls();
        active=true;
#endif
        const auto a=std::chrono::steady_clock::now();
        for (int i=0;i<frames;++i) op();
        const auto b=std::chrono::steady_clock::now();
#ifdef D6_PERF_ALLOC
        active=false;
        totals.provider+=countCalls()-before;
#endif
        times[s]=std::chrono::duration<double,std::micro>(b-a).count()/frames;
        require(times[s]>0,"invalid timer");
        observe(sig,warmup+(s+1)*frames);
    }
#ifdef D6_PERF_SITES
    std::fprintf(stderr,"%s,%d,lookup,0,%llu,0\n",name,n,lookups);
    for (unsigned i=0;i<used;++i)
        std::fprintf(stderr,"%s,%d,aligned,%p,%llu,%llu\n",name,n,
                     reinterpret_cast<void*>(sites[i].pc-1),sites[i].calls,sites[i].bytes);
#endif
    std::sort(times,times+reps);
    std::printf("%s,%d,%d,%d,%d,%d,%llu,%lld,%llu,%llu,%llu,%llu,%.9f,%.9f,%.9f,%.9f,%u,%.9g,%016llx\n",
        name,n,warmup,reps,frames,reps*frames*n,sig.prepared,totals.provider,
        totals.news,totals.newBytes,totals.aligned,totals.alignedBytes,
        times[0],times[reps/2],times[reps-1],times[reps/2]/n,sig.seeded,sig.vx,sig.hash);
}

Parameters motor(const Session& session,bool idle=false) {
    Parameters p;
    ok(Parameters::defaults(session,p));
    if (session.policy()) p.desc.preprocessing=D6_PRE_ORTHOGONAL;
    ok(p.setMotion(Axis::Twist,Motion::Locked));
    ok(p.setMotion(Axis::Swing1,Motion::Locked));
    ok(p.setDrive(Drive::X,{0,128,16,0,1}));
    p.useForceLimits(true);
    ok(p.setTarget(identityPose(),{idle?0.f:10000.f,0,0},{0,0,0}));
    return p;
}

struct Environment {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape shape{.1f};
};
void micro(const D6PrepApiV1& api,const Session& session,bool advanced) {
    Environment e;
    btRigidBody body(1,nullptr,&e.shape,btVector3(1,1,1));
    World w(&e.dispatcher,&e.broad,&e.config);
    w.setGravity(btVector3(0,0,0)); w.addRigidBody(&body,1,0);
    auto p=motor(session);
    auto local=identityPose(),off=identityPose();
    local.p.x=.125f; off.p.x=.25f;
    ok(p.setFrame(1,FrameSpace::Actor,local));
    Joint j;
    ok(j.create(session,w,1,nullptr,Endpoint(&body,off),p,Backend::PGS));
    D6InputV1 in;
    D6BatchV1 batch;
    ok(j.preview(in,batch));
    auto observe=[&](Signature& sig,int) { sig.raw(batch); };
    constexpr int warm=128,frames=4096;
    auto preview=[&]() { ok(j.preview(in,batch)); };
    if (advanced) {
        measure("preview_advanced",1,warm,frames,preview,observe);
    } else {
        measure("raw_api",1,warm,frames,[&]() {
            ok(api.prepare(&in,sizeof(in),&batch,sizeof(batch),D6PREP_MAX_ROWS));
        },observe);
        measure("session_prepare",1,warm,frames,[&]() { ok(session.prepare(in,batch)); },observe);
        BulletAdapter adapter(session);
        btPhysX1DConstraint rows[D6PREP_MAX_ROWS];
        btPhysXConstraintInvMassScale mass;
        btVector3 offset,a,b;
        measure("adapter_prepare",1,warm,frames,[&]() {
            ok(adapter.prepare(in,rows,D6PREP_MAX_ROWS,mass,offset,a,b,batch));
        },observe);
        measure("preview_static",1,warm,frames,preview,observe);
        // Includes one body pose write per operation to defeat exact-pose reuse.
        int tick=0;
        measure("preview_moving",1,warm,frames,[&]() {
            const btScalar x=btScalar(++tick)/65536;
            body.setCenterOfMassTransform(btTransform(btQuaternion::getIdentity(),btVector3(x,0,0)));
            preview();
        },[&](Signature& sig,int t) {
            require(in.body[1].p.x==float(t)/65536,"stale preview");
            sig.raw(batch);
        });
        JointInfo info;
        ok(j.info(info)); require(!info.prepareCalls,"preview consumed simulation callback");
        require(w.stepSimulation(dt,1,dt)==1,"micro step"); ok(w.lastStatus());
        btPhysXTgsJointRows snapshot;
        measure("last_rows",1,warm,frames,[&]() { ok(j.lastRows(snapshot)); },
                [&](Signature& sig,int) {
                    require(snapshot.m_rows.size()==3,"snapshot lost rows");
                    sig.add(snapshot.m_anchorB.x());
                    for (int i=0;i<3;++i) sig.add(snapshot.m_rows[i].m_velocityTarget);
                });
        ok(j.info(info)); require(info.prepareCalls==1,"snapshot repeated callback");
    }
    ok(j.destroy()); w.removeRigidBody(&body);
}

enum Kind { HostFree,AdapterFree,PGS,TGS,TypedPGS,TypedTGS,Cold,Warm,UpdatePGS,UpdateTGS,IdlePGS,IdleTGS };
void simulate(Module& mod,int n,Kind mode) {
    const char* names[]={"host_free","adapter_free","pgs","tgs","typed_pgs","typed_tgs",
                         "advanced_cold","advanced_warm","update_pgs","update_tgs","idle_pgs","idle_tgs"};
    const bool free=mode<=AdapterFree,advanced=mode==Cold || mode==Warm;
    const bool typed=mode==TypedPGS || mode==TypedTGS,update=mode==UpdatePGS || mode==UpdateTGS;
    const bool idle=mode==IdlePGS || mode==IdleTGS;
    const bool tgs=mode==TGS || mode==TypedTGS || mode==UpdateTGS || mode==IdleTGS;
    const auto route=tgs?Backend::TGS:Backend::PGS;
    Session session;
    ok(advanced?mod.acquireAdvanced(session):mod.acquire(session));
    Environment e;
    std::vector<std::unique_ptr<btRigidBody>> bodies;
    std::unique_ptr<btPhysXTgsDynamicsWorld> holder;
    World* manager=nullptr;
    if (mode==HostFree) holder.reset(new btPhysXTgsDynamicsWorld(&e.dispatcher,&e.broad,&e.config));
    else {
        manager=new World(&e.dispatcher,&e.broad,&e.config);
        holder.reset(manager);
    }
    auto& w=*holder;
    w.setGravity(btVector3(0,0,0));
    w.getSolverInfo().m_numIterations=12;
    w.getSolverInfo().m_solverMode|=SOLVER_USE_WARMSTARTING;
    if (mode==Warm) ok(manager->enablePgsCache());
    std::unique_ptr<Joint[]> joints(new Joint[n]);
    std::vector<Parameters> descriptors(n,motor(session,idle));
    for (int i=0;i<n;++i) {
        bodies.emplace_back(new btRigidBody(1,nullptr,&e.shape,btVector3(1,1,1)));
        auto* b=bodies.back().get();
        const btScalar y=btScalar(i);
        b->setCenterOfMassTransform(btTransform(btQuaternion::getIdentity(),btVector3(0,y,0)));
        b->setActivationState(DISABLE_DEACTIVATION);
        // Keep free bodies moving; the control measures the world overhead
        // with no solver rows. It is not an estimate of the solver alone.
        if (free) b->setLinearVelocity(btVector3(8,0,0));
        w.addRigidBody(b,1,0);
        if (free) continue;
        auto& p=descriptors[i];
        D6Pose anchor=identityPose(); anchor.p.y=float(y);
        ok(p.setFrame(0,FrameSpace::World,anchor));
        if (typed) ok(joints[i].createReferenced(session,*manager,i+1,nullptr,b,p,route));
        else ok(joints[i].create(session,w,i+1,nullptr,b,p,route));
    }
    constexpr int warmup=8,frames=32;
    int tick=0;
    auto step=[&]() {
        if (update) {
            const float target=10001.f+float((tick++)%32);
            for (int i=0;i<n;++i) {
                ok(descriptors[i].setTarget(identityPose(),{target,0,0},{0,0,0}));
                ok(joints[i].update(descriptors[i]));
            }
        }
        require(w.stepSimulation(dt,1,dt)==1 && w.getTgsStatus().isOk(),"world step");
        if (manager) ok(manager->lastStatus());
    };
    auto observe=[&](Signature& sig,int steps) {
        sig.prepared=0; sig.seeded=0;
        for (int i=0;i<n;++i) {
            const auto& b=*bodies[i];
            const auto vx=b.getLinearVelocity().x();
            const btScalar expected=free?8:idle?0:steps*16*dt;
            require(btFabs(vx-expected)<btScalar(1e-4),"different drive result");
            sig.vx=vx;
            sig.add(vx); sig.add(b.getCenterOfMassPosition().x());
            if (free) continue;
            JointInfo info;
            ok(joints[i].info(info));
            require(info.prepareCalls==U(steps) && info.completed==U(steps) && info.backend==route &&
                    info.feedbackValid && !info.broken,"unexpected preparations, route or failure");
            sig.prepared+=info.prepareCalls-warmup;
            sig.add(info.forceB.x()); sig.add(info.revision);
            if (advanced) {
                CacheInfo cache;
                ok(joints[i].cacheInfo(cache));
                if (mode==Warm)
                    require(cache.admission==D6_REUSE_READY && cache.captured==3 &&
                            cache.seeded==1,"warm cache not active");
                else require(cache.seeded==0,"unexpected warm start");
                sig.seeded+=cache.seeded;
            }
        }
    };
    measure(names[mode],n,warmup,frames,step,observe);
    for (int i=0;i<n;++i) {
        if (!free) ok(joints[i].destroy());
        w.removeRigidBody(bodies[i].get());
    }
}
}

int main(int argc,char** argv) try {
#ifdef D6_PERF_ALLOC
    constexpr int expected=4;
#else
    constexpr int expected=3;
#endif
    if (argc!=expected || std::strcmp(argv[2],"--bench")) return 2;
    Library real(argv[1]);
    auto api=real.api();
    const char* path=argv[1];
#ifdef D6_PERF_ALLOC
    path=argv[3];
    Library proxy(path);
    D6PolicyApiV1 policy={};
    ok(real.sym<D6PolicyQueryFn>(D6_POLICY_ENTRY)(D6PREP_ABI_V1,sizeof(policy),&policy));
    using Pure=D6PrepareFn(*)(uint32_t);
    const auto pure=reinterpret_cast<Pure>(dlsym(real.h,"d6pure_query"));
    using Bind=void(*)(const D6PrepApiV1*,const D6PolicyApiV1*,int);
    proxy.sym<Bind>("d6perf_bind")(&api,&policy,pure && pure(D6PREP_ABI_V1)==api.prepare);
    countCalls=proxy.sym<U(*)()>("d6perf_calls");
    api=proxy.api();
    btAlignedAllocSetCustom(backing,std::free);
#endif
    Module module;
    ok(module.open(path));
    std::puts("mode,joints,warmup,repeats,frames,calls,prepare_calls,provider_calls,new_count,new_bytes,"
              "aligned_count,aligned_bytes,min_us,median_us,max_us,median_joint_us,last_seeded,vx,checksum");
    {
        Session basic,advanced;
        ok(module.acquire(basic)); ok(module.acquireAdvanced(advanced));
        micro(api,basic,false); micro(api,advanced,true);
    }
    for (int n:{8,32,128})
        for (int i=HostFree;i<=IdleTGS;++i) simulate(module,n,Kind(i));
    ok(module.close());
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"profile failure: %s\n",e.what()); return 1;
}
#endif
