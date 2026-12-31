// Count actual provider calls, independently of JointInfo and the trace.
// Two world-to-body motors share one dynamic body and drive orthogonal axes.
#include <d6x/host.hpp>
#include <d6p/host.h>
#include <btBulletDynamicsCommon.h>
#include <dlfcn.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::string(#x)+" at "+std::to_string(__LINE__)); } while(0)
#define OK(x) do { const auto rc_=(x); if (rc_!=D6_OK) throw std::runtime_error(std::string(#x)+" status "+std::to_string(rc_)+" at "+std::to_string(__LINE__)); } while(0)
using Counts=uint64_t(*)();
constexpr unsigned motors=2;
constexpr double dt=1./128;
constexpr int force[motors]={8,-4};
constexpr uint32_t backend[motors]={D6X_PGS,D6X_TGS};
constexpr uint32_t mode[motors]={D6_PRE_ORTHOGONAL,D6_PRE_SORT};
constexpr uint64_t id[motors]={101,903};
bool near(double a,double b){return std::abs(a-b)<1e-6;}

void verify(const D6PTraceV2& t,unsigned axis,unsigned substep,const D6XJointInfoV2& info){
    CHECK(t.version==D6P_ABI_V2 && t.size==sizeof t && t.substep==substep);
    CHECK(t.id==id[axis] && t.backend==backend[axis] && t.revision==info.revision);
    CHECK(t.completed==info.completed+substep && t.sampled && t.interleaved && t.iterations);
    CHECK(t.disabled_host_preprocessing && t.plan.mode==mode[axis]);
    CHECK(t.plan.source.count==1 && t.plan.active.count==1);
    const auto& r=t.plan.source.rows[0];
    CHECK(r.kind==D6_ROW_DRIVE && r.axis==int(axis) && (r.flags&D6_OUTPUT_FORCE));
    const auto& x=t.input;
    const auto& y=t.result;
    CHECK(x.count==1 && x.backend_to_active[0]==0 && x.phases && x.phases==y.phases);
    if(backend[axis]==D6X_TGS)CHECK(x.phases==(D6P_POSITION|D6P_VELOCITY));
    CHECK(y.active_count==1 && y.source_count==1 && !y.omitted_source_mask);
    CHECK(y.sorted_to_source[0]==0 && y.sorted_to_active[0]==0 && y.active_to_backend[0]==0);
    // Both motors remain force-limited. Use the last cumulative sample only.
    const unsigned last=x.phases&D6P_VELOCITY?2:x.phases&D6P_POSITION?1:0;
    CHECK(near(t.final_total[0],-force[axis]*dt));
    CHECK(near(x.total[last][0],t.final_total[0]));
    CHECK(near(y.filtered[last][0],t.final_total[0]));
    for(unsigned f=0;f<3;++f)if(x.phases&(1u<<f)){
        CHECK(y.active[f][0]==float(x.total[f][0]));
        CHECK(y.source[f][0]==y.active[f][0] && y.filtered[f][0]==y.source[f][0]);
    }
}

void run(const D6XApiV2& api,D6XHandle session,Counts counts){
    D6XHostV2 host{};
    D6PHostV2 map{};
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6P_EXT_HOST,D6X_ABI_V2,sizeof map,&map));
    CHECK(map.trace_bytes==sizeof(D6PTraceV2) && map.scalar_bytes==sizeof(btScalar));
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    btRigidBody body(1,nullptr,&shape,btVector3(1,1,1));
    d6x::World sim(&dispatcher,&broad,&cfg);
    D6XHandle w=0,b=0,j[motors]={};
    OK(sim.bind(w));
    sim.setGravity(btVector3(0,0,0));
    sim.setTgsIterations(2,1);
    sim.getSolverInfo().m_numIterations=3;
    sim.getSolverInfo().m_solverMode&=~(SOLVER_USE_WARMSTARTING|SOLVER_RANDMIZE_ORDER);
    body.setActivationState(DISABLE_DEACTIVATION);
    sim.addRigidBody(&body,1,0);
    OK(sim.track(body,b));
    D6InputV1 input{};
    OK(api.defaults(session,&input,sizeof input));
    for(unsigned a=0;a<motors;++a){
        D6XJointV2 q{};
        q.version=D6X_ABI_V2;q.size=sizeof q;q.id=id[a];q.backend=backend[a];
        q.bodies[1]=b;
        q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
        q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
        q.desc=input.desc;q.desc.preprocessing=mode[a];q.desc.limits_are_forces=1;
        q.desc.axis[a].drive={0,128,float(std::abs(force[a])),0,1};
        q.desc.axis[a].target_velocity=float(force[a]);
        OK(host.create(session,w,&q,sizeof q,&j[a]));
    }
    const D6XHandle reverse[]={j[1],j[0]},duplicate[]={j[1],j[1]};
    D6XStepV2 step{D6X_ABI_V2,sizeof step,3,0,dt};
    std::vector<D6PTraceV2> traces(motors*step.substeps);
    std::memset(traces.data(),0xa5,traces.size()*sizeof(D6PTraceV2));
    auto reject=[&](const D6XHandle* list,unsigned capacity,D6Status status){
        std::vector<unsigned char> prior(traces.size()*sizeof(D6PTraceV2));
        std::memcpy(prior.data(),traces.data(),prior.size());
        const auto v=body.getLinearVelocity(),p=body.getCenterOfMassPosition();
        const auto before=counts();
        const auto rc=map.step(w,&step,sizeof step,list,motors,traces.data(),sizeof(D6PTraceV2),capacity);
        CHECK(rc==status && !std::memcmp(prior.data(),traces.data(),prior.size()));
        CHECK(before==counts() && body.getLinearVelocity()==v && body.getCenterOfMassPosition()==p);
    };
    reject(reverse,unsigned(traces.size())-1,D6_CAPACITY);
    reject(duplicate,unsigned(traces.size()),D6_INVALID);

    unsigned steps=0,prepares=0,transforms=0;
    for(unsigned n:{3u,2u}){
        step.substeps=n;
        D6XJointInfoV2 start[motors]{};
        for(unsigned a=0;a<motors;++a)OK(host.info(w,j[a],&start[a],sizeof start[a]));
        const uint64_t before=counts();
        OK(map.step(w,&step,sizeof step,reverse,motors,traces.data(),sizeof(D6PTraceV2),n*motors));
        const uint64_t after=counts();
        const uint32_t built=uint32_t(after>>32)-uint32_t(before>>32);
        const uint32_t transformed=uint32_t(after)-uint32_t(before);
        CHECK(built==motors*n && transformed==motors*n);
        prepares+=built;transforms+=transformed;steps+=n;
        for(unsigned s=0;s<n;++s)for(unsigned k=0;k<motors;++k){
            const unsigned a=motors-1-k;
            verify(traces[s*motors+k],a,s+1,start[a]);
        }
        for(unsigned a=0;a<motors;++a){
            D6XJointInfoV2 info{};
            OK(host.info(w,j[a],&info,sizeof info));
            CHECK(info.feedback_valid && info.completed==steps && info.prepare_calls==start[a].prepare_calls+n);
            CHECK(near(info.force[1][a],force[a]) && near(info.force[1][1-a],0));
            CHECK(near(body.getLinearVelocity()[a],double(steps)*force[a]*dt));
        }
        CHECK(near(body.getLinearVelocity().z(),0) && counts()==after);
    }
    // The second requested handle fails. Keep even the first trace unmodified.
    OK(host.control(w,j[0],D6X_DISABLE));
    reject(reverse,unsigned(traces.size()),D6X_NO_SAMPLE);
    OK(host.destroy(w,j[0]));
    reject(reverse,unsigned(traces.size()),D6X_STALE);
    // Reconfigure the surviving TGS joint as a genuinely free joint.
    // A legal empty batch must not carry the preceding motor's impulse.
    D6XJointV2 free{};
    OK(host.get(w,j[1],&free,sizeof free));
    free.desc=input.desc;
    free.desc.omit_zero_equalities=1;
    free.desc.preprocessing=D6_PRE_IMPROVED_SLERP;
    OK(host.update(w,j[1],&free,sizeof free));
    step.substeps=1;
    for(auto route:{D6X_TGS,D6X_PGS}) {
        if(route==D6X_PGS)OK(host.reroute(w,j[1],route));
        D6PTraceV2 t{};
        OK(map.step(w,&step,sizeof step,&j[1],1,&t,sizeof t,1));
        CHECK(t.id==id[1] && t.backend==unsigned(route) && t.completed==++steps &&
              !t.sampled && !t.input.phases && !t.iterations && !t.result.active_count &&
              !t.plan.source.count && !t.result.source_count && !t.final_total[0]);
        CHECK(near(body.getLinearVelocity().x(),5*force[0]*dt) && near(body.getLinearVelocity().y(),5*force[1]*dt));
    }
    std::printf("EMPTY PASS TGS->PGS: two free steps, no stale totals\n");
    steps-=2;
    OK(host.destroy(w,j[1]));
    OK(sim.untrack(b));sim.removeRigidBody(&body);OK(sim.unbind());
    std::printf("MULTI PASS scalar=%zu joints=%u substeps=%u traces=%u prepare=%u transform=%u "
                "atomic_rejections=4 vx=%.9g vy=%.9g\n",sizeof(btScalar),motors,steps,motors*steps,
                prepares,transforms,double(body.getLinearVelocity().x()),double(body.getLinearVelocity().y()));
}
}

int main(int argc,char** argv)try{
    CHECK(argc==2 && argv[1][0]=='/');
    void* counter=dlopen(argv[1],RTLD_NOW|RTLD_LOCAL);
    if(!counter)throw std::runtime_error(dlerror());
    auto counts=reinterpret_cast<Counts>(dlsym(counter,"d6_counts"));
    CHECK(counts && !dlsym(counter,D6PURE_ENTRY));
    D6XApiV2 api{};
    D6XHandle module=0,session=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],uint32_t(std::strlen(argv[1])),&module));
    OK(api.acquire(module,0,&session));
    D6PHostV2 rejected{};
    CHECK(api.extension(session,D6P_EXT_HOST,D6P_ABI_V2,sizeof rejected,&rejected)==D6_UNSUPPORTED);
    OK(api.release(session));session=0;
    OK(api.acquire(module,D6X_ADVANCED,&session));
    run(api,session,counts);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(dlclose(counter)==0);
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"multi: %s\n",e.what());return 1;}
