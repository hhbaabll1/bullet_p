// Two independent solver worlds receive only the same public input data.
// The original process owns its history. Its rows and candidates never feed
// the host. No restart: only position seeds are legal in either world.
#include <d6c/host.h>
#include <d6x/host.hpp>
#include <d6x/original.h>
#include <btBulletDynamicsCommon.h>
#include <dlfcn.h>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <string>
#include <stdexcept>

namespace {
using H=D6XHandle;
constexpr unsigned position=4,velocity=2,steps=5;
constexpr float dt=1.f/128;
enum Scene { Lock,Sort,Offset,Drive,Scaled,Rotate,RotateMixed,Teleport,End };
const char* names[]={"lock","sorted_zero","offset_hard","slerp","scaled","moving","moving_mixed","teleport"};
unsigned cases=0,frames=0,ready=0,seeds=0,nonzero=0,moving=0,inverted=0,exact=0,fields=0;
unsigned tick=0;
const char* current="";
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) do{auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::string(#x)+" code "+std::to_string(rc_)+" line "+std::to_string(__LINE__));}while(0)
struct Runtime {
    D6XApiV2 api{};
    H module=0,session=0;
    void start(D6XQueryFn q,const char* path){
        CHECK(q);
        OK(q(D6X_ABI_V2,sizeof api,&api));
        OK(api.open(path,uint32_t(std::strlen(path)),&module));
        OK(api.acquire(module,D6X_ADVANCED,&session));
    }
    void stop(){
        OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    }
};
btVector3 vec(D6Vec3 v){return {v.x,v.y,v.z};}
void match(const char* field,double a,double b){
    ++fields;
    exact+=a==b;
    if(!std::isfinite(a) || !std::isfinite(b) || std::abs(a-b)>2e-5*std::abs(a)+1e-32){
        std::fprintf(stderr,"%s worker %.17g host %.17g\n",field,a,b);
        throw std::runtime_error("cache value mismatch");
    }
}
struct Test {
    D6XOriginalV2 o{};
    D6XHostV2 host{};
    D6KHostV2 k{};
    D6CHostV2 c{};
    FILE* csv=nullptr;
    void run(Scene scene,bool apply,H worker,H local){
        current=names[scene];tick=0;
        D6OWorld world{};D6OBody body{};D6OJoint joint{};
        OK(o.defaults(&world,sizeof world,&body,sizeof body,&joint,sizeof joint));
        world.solver_mode=0;world.position_iterations=position;world.velocity_iterations=velocity;
        world.iterations=position+velocity;world.flags=apply?D6O_WARM:0;
        unsigned flags=D6C_SNAPSHOT|D6C_CACHE;
        if(apply)flags|=D6C_APPLY;
        D6COptionsV2 options{D6C_ABI_V2,sizeof options,flags,0};
        const bool rotates=scene==Rotate || scene==RotateMixed;
        const bool mixed=scene==Offset || scene==Drive || scene==RotateMixed;
        const bool scaled=scene==Scaled || scene==RotateMixed;
        auto allow=[&](unsigned original,unsigned permission){
            world.flags|=original;options.reuse_flags|=permission;
        };
        auto& d=joint.desc;
        body.id=5;joint.id=23;
        joint.bodies[rotates?0:1]=body.id;
        joint.options=D6O_SNAPSHOT|D6O_CACHE;
        joint.disable_collision=1;
        if(mixed)allow(D6O_MIXED,D6_REUSE_ALLOW_MIXED);
        if(rotates)allow(D6O_MOVING,D6_REUSE_ALLOW_MOVING);
        if(rotates && mixed)allow(D6O_MOVING_MIXED,D6_REUSE_ALLOW_MOVING_MIXED);
        if(scaled){
            allow(D6O_SCALED,D6_REUSE_ALLOW_SCALED);
            if(rotates)d.mass_scale.linear0=.5f;
            else d.mass_scale.linear1=.5f;
        }
        d.preprocessing=mixed?D6_PRE_ORTHOGONAL:D6_PRE_LEGACY;
        if(scene!=Drive)d.axis[0].motion=D6_LOCKED;
        if(scene==Sort){
            d.preprocessing=D6_PRE_SORT;
            // A zero-cap drive still has an active row and a seed mask bit.
            d.axis[2].drive={0,8,0,0,1};d.axis[2].target_velocity=.125f;
        }else if(scene==Offset){
            d.frame[0].p.y=d.frame[1].p.y=1;
            d.angular_locked=4;
        }else if(scene==Drive){
            d.preprocessing=D6_PRE_IMPROVED_SLERP;
            d.angular_config=D6_SLERP;
            // The saturated angular drive opposes exactly the applied torque.
            d.slerp={0,128,8,1,1};d.angular_velocity.x=-1;
            body.inertia={1,2,4};
        }else if(rotates){
            // Spin freely about the COM. Two locks rotate with endpoint A
            // while their current projected load stays away from zero.
            d.axis[1].motion=D6_LOCKED;body.angular.z=.5f;
            body.inertia={1,2,4};
        }

        H reference=0;OK(o.create(worker,&world,sizeof world,&reference));
        try{
            OK(o.add_body(reference,&body,sizeof body));
            OK(o.add_joint(reference,&joint,sizeof joint));
            btDefaultCollisionConfiguration conf;
            btCollisionDispatcher dispatcher(&conf);
            btDbvtBroadphase broad;
            btSphereShape sphere(body.dimensions.x);
            btRigidBody b(body.mass,nullptr,&sphere,vec(body.inertia));
            d6x::World sim(&dispatcher,&broad,&conf);
            sim.setGravity(vec(world.gravity));
            auto& info=sim.getSolverInfo();
            info.m_solverMode=0;info.m_numIterations=position+velocity;
            info.m_splitImpulse=false;info.m_leastSquaresResidualThreshold=-1;
            H w=0,bid=0,j=0;
            OK(sim.bind(w));
            b.setActivationState(DISABLE_DEACTIVATION);b.setFlags(body.gyro);
            b.setAngularVelocity(vec(body.angular));sim.addRigidBody(&b,body.group,body.mask);
            OK(sim.track(b,bid));
            D6XJointV2 q{};
            q.version=D6X_ABI_V2;q.size=sizeof q;q.backend=D6X_PGS;
            q.desc=d;q.id=joint.id;
            for(int a=0;a<2;++a){
                q.actor_in_com[a]=d6::identityPose();
                q.frame_space[a]=joint.bodies[a]?D6X_FRAME_COM:D6X_FRAME_WORLD;
                q.bodies[a]=joint.bodies[a]?bid:0;
            }
            OK(k.create(local,w,&q,sizeof q,position,&j));
            OK(c.configure(w,j,&options,sizeof options));
            for(tick=1;tick<=steps;++tick){
                const bool displaced=scene==Teleport && tick==steps;
                D6OChange change{};change.version=D6X_ABI_V2;change.size=sizeof change;change.id=body.id;
                if(displaced){
                    // Compare the biased position total and unbiased velocity
                    // total before the next step could see different integrators.
                    change.action=D6O_POSE;change.pose.q.w=1;change.pose.p.x=.125f;
                    OK(o.change(reference,&change,sizeof change));
                    btTransform at;at.setIdentity();at.setOrigin(vec(change.pose.p));
                    b.setCenterOfMassTransform(at);b.setInterpolationWorldTransform(at);
                }
                change.action=D6O_FORCE;
                change.linear.x=scene==Drive?0.f:float(4+tick);
                if(rotates)change.linear.y=-2;
                if(scene==Drive)change.angular.x=8;
                if(scene==Offset)change.angular.z=2;
                OK(o.change(reference,&change,sizeof change));
                b.applyCentralForce(vec(change.linear));b.applyTorque(vec(change.angular));
                D6OStep os{D6X_ABI_V2,sizeof os,dt,dt,0,0};
                D6OStats stats{};
                OK(o.step(reference,&os,sizeof os,&stats,sizeof stats));
                CHECK(stats.completed==1 && stats.total==tick && stats.position_phases==1 && stats.velocity_phases==1);
                D6OResult ref{};
                OK(o.result(reference,joint.id,&ref,sizeof ref));
                CHECK(ref.rows_valid && ref.snapshot_valid && ref.cache_valid && ref.count && ref.count==ref.source_count);
                CHECK(ref.snapshot_substep==tick && ref.cache_substep==tick && ref.snapshot_dt==dt);
                D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,dt};
                D6KTraceV2 detail{};
                if(tick&1)OK(host.step(w,&step,sizeof step));
                else OK(k.step(w,&step,sizeof step,&j,1,&detail,sizeof detail,1));
                D6CReportV2 p{};D6CSnapshotV2 s{};
                OK(c.report(w,j,&p,sizeof p));OK(c.snapshot(w,j,&s,sizeof s));
                CHECK(p.backend==D6X_PGS && p.position_iterations==position && p.velocity_iterations==velocity);
                CHECK(s.context.dt==dt && s.context.substep==tick && p.context.substep==tick);
                CHECK(s.context.position_iterations==position && s.context.velocity_iterations==velocity);
                CHECK(!bool(s.context.flags&D6_REUSE_SINGLE_STAGE) && !bool(s.context.flags&D6_REUSE_RESTART_VELOCITY));
                CHECK(bool(s.context.flags&D6_REUSE_WARM_START)==apply);
                CHECK(s.plan.mode==d.preprocessing && s.plan.active.count==ref.count && s.plan.source.count==ref.source_count);
                CHECK(s.map.phases==(D6P_POSITION|D6P_VELOCITY));
                CHECK(p.had_history==ref.had_history && p.had_history==unsigned(tick>1));
                CHECK(p.admission==ref.admission && p.capture==ref.capture && p.capture==D6_REUSE_READY);
                CHECK(p.admission==(displaced?D6_REUSE_EXTERNAL_POSE_CHANGED:(tick==1?D6_REUSE_NO_HISTORY:D6_REUSE_READY)));
                if(displaced)CHECK(ref.source_position[0]!=ref.source_velocity[0]);
                const bool admitted=ref.admission==D6_REUSE_READY;
                const auto& x=ref.candidate;
                const auto& y=p.candidate;
                if(admitted){
                    ++ready;
                    CHECK(x.count==ref.count && x.count==y.count && x.substep==y.substep);
                    CHECK(x.position_clamped==y.position_clamped && x.velocity_clamped==y.velocity_clamped);
                    CHECK(x.basis_inverted==y.basis_inverted && x.basis_inverted==unsigned(mixed));
                    CHECK(x.prepared_rows_reused==y.prepared_rows_reused && x.prepared_basis_changed==y.prepared_basis_changed);
                    CHECK(x.moving_basis_predicted==y.moving_basis_predicted && x.moving_basis_predicted==unsigned(rotates));
                    match("condition",x.basis_condition,y.basis_condition);
                    moving+=x.moving_basis_predicted;inverted+=x.basis_inverted;
                }
                const unsigned expected=apply && admitted?(1u<<ref.count)-1:0;
                CHECK(ref.position_seed_rows==expected && p.position_seed_rows==expected);
                CHECK(!ref.velocity_seed_rows && !p.velocity_seed_rows);
                if(!expected)CHECK(!p.nonzero_seed_rows);
                for(unsigned i=0;i<ref.count;++i){
                    const auto& a=s.plan.active.rows[i];
                    CHECK(s.plan.origin[i]==ref.origin[i] && a.kind==ref.prepared[i].kind && a.axis==ref.prepared[i].axis);
                    CHECK(s.plan.source.rows[i].kind==ref.source[i].kind && s.plan.source.rows[i].axis==ref.source[i].axis);
                    const auto& r=ref.diag[i];
                    match("position total",r.position_impulse,s.map.active[1][i]);
                    match("velocity total",r.velocity_impulse,s.map.active[2][i]);
                    match("source position",ref.source_position[i],s.map.source[1][i]);
                    match("source velocity",ref.source_velocity[i],s.map.source[2][i]);
                    if(!(tick&1)){
                        CHECK(detail.rows[i].position_count==position && detail.rows[i].velocity_count==velocity);
                        CHECK(float(detail.rows[i].position_impulse)==s.map.active[1][i]);
                        CHECK(float(detail.rows[i].velocity_impulse)==s.map.active[2][i]);
                    }
                    if(admitted){
                        match("candidate P",x.position[i],y.position[i]);
                        match("candidate V",x.velocity[i],y.velocity[i]);
                    }
                    if(expected){
                        ++seeds;nonzero+=x.position[i]!=0;
                        CHECK(bool(p.nonzero_seed_rows&(1u<<i))==bool(x.position[i]));
                        match("actual P seed",x.position[i],p.seed[i]);
                    }
                    std::fprintf(csv,"%s,%zu,%d,%u,%u,%d,%d,%u,%u,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                      current,sizeof(btScalar),int(apply),tick,i,p.admission,p.capture,p.position_seed_rows,p.velocity_seed_rows,
                      unsigned(admitted&&y.basis_inverted),unsigned(admitted&&y.moving_basis_predicted),
                      double(r.position_impulse),double(s.map.active[1][i]),double(r.velocity_impulse),double(s.map.active[2][i]),
                      double(ref.source_position[i]),double(s.map.source[1][i]),double(ref.source_velocity[i]),double(s.map.source[2][i]),
                      double(x.position[i]),double(y.position[i]),double(x.velocity[i]),double(y.velocity[i]),expected?double(p.seed[i]):0.0);
                }
                ++frames;
            }
            OK(host.destroy(w,j));OK(sim.untrack(bid));sim.removeRigidBody(&b);OK(sim.unbind());
        }catch(...){
            char error[512]{};
            if(o.last_error(reference,error,sizeof error)==D6_OK && *error)std::fprintf(stderr,"worker %s\n",error);
            o.destroy(reference);throw;
        }
        OK(o.destroy(reference));++cases;
    }
};
}
int main(int argc,char** argv)try{
    CHECK(argc==4);
    void* lib=dlopen(argv[2],RTLD_NOW|RTLD_LOCAL);
    if(!lib)throw std::runtime_error(dlerror());
    Runtime worker,local;Test test;
    worker.start(reinterpret_cast<D6XQueryFn>(dlsym(lib,D6X_ENTRY)),argv[1]);
    local.start(d6x_host_query,argv[1]);
    auto& o=test.o;auto& h=test.host;auto& k=test.k;auto& c=test.c;
    OK(worker.api.extension(worker.session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
    OK(local.api.extension(local.session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(local.api.extension(local.session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(local.api.extension(local.session,D6C_EXT_HOST,D6C_ABI_V2,sizeof c,&c));
    CHECK(c.scalar_bytes==sizeof(btScalar) && o.scalar_bytes==4);
    test.csv=std::fopen(argv[3],"w");CHECK(test.csv);
    std::fprintf(test.csv,"case,bytes,apply,step,index,admission,capture,position_mask,velocity_mask,inverted,moving,worker_p,host_p,worker_v,host_v,worker_source_p,host_source_p,worker_source_v,host_source_v,worker_candidate_p,host_candidate_p,worker_candidate_v,host_candidate_v,applied_p\n");
    for(int n=0;n<End;++n)for(bool apply:{false,true})test.run(Scene(n),apply,worker.session,local.session);
    CHECK(cases==16 && frames==80 && ready==62 && moving==16 && inverted==24 && seeds>nonzero && nonzero>0);
    CHECK(!std::ferror(test.csv) && !std::fclose(test.csv));
    local.stop();worker.stop();CHECK(!dlclose(lib));
    std::printf("WORKER PASS host=%zu cases=%u frames=%u ready=%u inverted=%u moving=%u seeds=%u nonzero=%u fields=%u exact=%u\n",
                sizeof(btScalar),cases,frames,ready,inverted,moving,seeds,nonzero,fields,exact);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"worker case=%s index=%u step=%u %s\n",current,cases,tick,e.what());
    return 1;
}
