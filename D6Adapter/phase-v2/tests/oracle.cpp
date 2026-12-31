// X10: the frozen FP32 worker and the in-process world see the same initial
// conditions and loads only. Neither simulation receives the other's results.
#include <d6t/host.h>
#include <d6x/host.hpp>
#include <d6x/original.h>
#include <btBulletDynamicsCommon.h>
#include <dlfcn.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

namespace {
using H=D6XHandle;
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) do{auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::string(#x)+" status "+std::to_string(rc_)+" line "+std::to_string(__LINE__));}while(0)
struct Runtime {
    D6XApiV2 api{};
    H module=0,session=0;
    void start(D6XQueryFn q,const char* provider){
        CHECK(q);OK(q(D6X_ABI_V2,sizeof api,&api));
        OK(api.open(provider,std::strlen(provider),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    }
    void stop(){OK(api.release(session));OK(api.close(module));OK(api.can_unload());}
};
btVector3 vec(D6Vec3 v){return {v.x,v.y,v.z};}
btVector3 vec(const double* v){return {btScalar(v[0]),btScalar(v[1]),btScalar(v[2])};}
enum Scene { Coupled,ForceCap,ImpulseCap,Scaled,SmallLoad };
const char* names[]={"offset_pair","force_cap","impulse_cap","scaled_pair","small_load"};
int scene=0;
unsigned mode=0,tick=0;
struct Test {
    D6XOriginalV2 o{};
    D6XHostV2 host{};
    D6KHostV2 k{};
    D6CHostV2 c{};
    D6RHostV2 r{};
    D6THostV2 t{};
    FILE* csv=nullptr;
    unsigned cases=0,frames=0,rows=0,fields=0,exact=0,failed=0;
    unsigned pSeeds=0,vSeeds=0,distinct=0,biased=0,limits=0,small=0;
    double witness[8]{};
    void compare(const char* name,int index,double a,double b,double tol=2e-5){
        ++fields;exact+=a==b;
        double diff=std::abs(a-b);
        bool pass=std::isfinite(a) && std::isfinite(b) && diff<=tol;
        if(!pass && ++failed<=14)
            std::fprintf(stderr,"%s mode=%u tick=%u %s[%d] original %.17g host %.17g tol %.5g\n",
                         names[scene],mode,tick,name,index,a,b,tol);
        std::fprintf(csv,"%s,%zu,%u,%u,%u,%u,%s,%d,%.17g,%.17g,%.17g,%.17g,%d\n",
                     names[scene],sizeof(btScalar),mode&1,(mode>>1)&1,mode>>2,tick,
                     name,index,a,b,diff,tol,int(pass));
    }
    void vector(const char* name,btVector3 a,btVector3 b,int start=0){
        for(int axis=0;axis<3;++axis)compare(name,axis+start,a[axis],b[axis]);
    }
    void run(H worker,H local){
        const bool restart=mode&1,warm=mode&2,stored=mode&4;
        const bool scaled=scene==Scaled,pair=scene==Coupled || scaled,cap=scene==ForceCap || scene==ImpulseCap;
        const float dt=cap?1.f/256:1.f/128;
        const unsigned positions=pair?2:4,velocities=pair?1:2;
        D6OWorld world{};D6OBody body{};D6OJoint joint{};
        OK(o.defaults(&world,sizeof world,&body,sizeof body,&joint,sizeof joint));
        world.solver_mode=0;world.position_iterations=positions;world.velocity_iterations=velocities;
        world.iterations=positions+velocities;
        world.flags=(restart?D6O_RESTART:0)|(warm?D6O_WARM:0)|(stored?D6O_STORED:0)|(scaled?D6O_SCALED:0);
        body.id=5;joint.id=23;joint.bodies[1]=body.id;joint.disable_collision=1;
        joint.options=D6O_SNAPSHOT|D6O_CACHE|D6O_FEEDBACK;
        auto& d=joint.desc;
        d.preprocessing=D6_PRE_LEGACY;
        if(pair){
            // The off-centre lock and angular locks share an angular response.
            // The final angular scan restores zero spin, while finite PGS leaves
            // distinct X velocities for continuation and restart.
            d.axis[0].motion=D6_LOCKED;d.angular_locked=7;
            d.frame[0].p.y=d.frame[1].p.y=1;
            body.pose.p.x=1.f/32;body.linear.x=.125f;
            if(scaled)d.mass_scale.linear1=d.mass_scale.angular1=.5f;
        }else if(cap){
            d.limits_are_forces=scene==ForceCap;
            d.axis[0].drive={0,128,2,0,1};d.axis[0].target_velocity=64;
            // The second, hidden drive affects motion but contributes no force.
            d.axis[1].drive={0,128,1,0,0};d.axis[1].target_velocity=-64;
            body.angular.x=.5f;
        }else{
            // In FP32 a large position correction can swallow the true velocity
            // load. Restart has to retain the original external impulse.
            d.axis[0].motion=D6_LOCKED;body.pose.p.x=128;
        }
        D6TOptionsV2 opt{D6T_ABI_V2,sizeof opt,positions,velocities,0,0};
        if(restart)opt.flags|=D6T_RESTART;
        if(warm)opt.flags|=D6T_WARM;
        if(scaled)opt.flags|=D6T_ALLOW_SCALED;
        D6COptionsV2 cache{D6C_ABI_V2,sizeof cache,warm?7u:3u,scaled?unsigned(D6_REUSE_ALLOW_SCALED):0u};
        // The cap cases spin continuously. Compare mass in the proper local
        // frame rather than the rounded world inertia tensor at each tick.
        if(cap){world.flags|=D6O_MOVING;cache.reuse_flags|=D6_REUSE_ALLOW_MOVING;}
        H original=0;
        OK(o.create(worker,&world,sizeof world,&original));
        try{
            OK(o.add_body(original,&body,sizeof body));OK(o.add_joint(original,&joint,sizeof joint));
            btDefaultCollisionConfiguration config;
            btCollisionDispatcher dispatcher(&config);
            btDbvtBroadphase broad;
            btSphereShape sphere(body.dimensions.x);
            btRigidBody b(body.mass,nullptr,&sphere,vec(body.inertia));
            d6x::World sim(&dispatcher,&broad,&config);
            H w=0,id=0,j=0;OK(sim.bind(w));sim.setGravity(vec(world.gravity));
            auto& info=sim.getSolverInfo();
            info.m_splitImpulse=false;info.m_solverMode=0;info.m_numIterations=positions+velocities;
            info.m_leastSquaresResidualThreshold=-1;
            b.setFlags(body.gyro);b.setActivationState(DISABLE_DEACTIVATION);
            btTransform start=btTransform::getIdentity();start.setOrigin(vec(body.pose.p));
            b.setCenterOfMassTransform(start);b.setInterpolationWorldTransform(start);
            b.setLinearVelocity(vec(body.linear));b.setAngularVelocity(vec(body.angular));
            sim.addRigidBody(&b,body.group,body.mask);OK(sim.track(b,id));
            D6XJointV2 q{};
            q.version=D6X_ABI_V2;q.size=sizeof q;q.backend=D6X_PGS;q.id=joint.id;q.desc=d;
            q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
            q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;q.bodies[1]=id;
            OK(k.create(local,w,&q,sizeof q,0,&j));
            OK(r.set_stored(w,stored));OK(c.configure(w,j,&cache,sizeof cache));
            for(tick=1;tick<=(scene==SmallLoad?1u:4u);++tick){
                D6OChange change{};change.version=D6X_ABI_V2;change.size=sizeof change;
                change.id=body.id;change.action=D6O_FORCE;
                if(pair){change.linear.x=float(4+tick);change.angular.z=2;}
                else if(cap)change.angular.x=8;
                else change.linear.x=0x1p-12f;
                OK(o.change(original,&change,sizeof change));
                b.applyCentralForce(vec(change.linear));b.applyTorque(vec(change.angular));
                const auto before=b.getCenterOfMassPosition();
                D6OStep os{D6X_ABI_V2,sizeof os,dt,dt,0,0};D6OStats stats{};
                OK(o.step(original,&os,sizeof os,&stats,sizeof stats));
                CHECK(stats.completed==1 && stats.total==tick && stats.position_phases==1 && stats.velocity_phases==1);
                D6OResult ref{};D6OState state{};
                OK(o.result(original,joint.id,&ref,sizeof ref));OK(o.state(original,body.id,&state,sizeof state));
                CHECK(state.motion_valid && state.integrated && state.motion_substep==tick);
                CHECK(ref.snapshot_valid && ref.cache_valid && ref.rows_valid && ref.feedback_valid);
                CHECK(ref.feedback.substep==tick && ref.feedback.dt==dt && ref.count && ref.count==ref.source_count);
                D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,dt};
                OK(t.step(w,&opt,sizeof opt,&step,sizeof step));
                D6TTraceV2 tr{};D6RTraceV2 kernels{};D6CSnapshotV2 snapshot{};D6CReportV2 p{};D6XJointInfoV2 result{};
                OK(t.read(w,j,&tr,sizeof tr));OK(r.read(w,j,&kernels,sizeof kernels));
                OK(c.snapshot(w,j,&snapshot,sizeof snapshot));OK(c.report(w,j,&p,sizeof p));OK(host.info(w,j,&result,sizeof result));
                CHECK(tr.flags==opt.flags && tr.stored==unsigned(stored) && tr.integrated==2);
                CHECK(tr.count==ref.count && kernels.count==ref.count && tr.position_iterations==positions && tr.velocity_iterations==velocities);
                CHECK(result.feedback_valid && result.completed==tick && result.prepare_calls==tick);
                CHECK(snapshot.map.phases==(D6P_POSITION|D6P_VELOCITY) && snapshot.map.source_count==ref.source_count);
                CHECK(p.position_iterations==positions && p.velocity_iterations==velocities);
                CHECK(!(p.context.flags&D6_REUSE_SINGLE_STAGE));
                CHECK(bool(p.context.flags&D6_REUSE_WARM_START)==warm && bool(p.context.flags&D6_REUSE_RESTART_VELOCITY)==restart);
                CHECK(bool(p.context.flags&D6_REUSE_STORED_DELTA)==stored);
                CHECK(p.had_history==ref.had_history && p.capture==ref.capture && ref.capture==D6_REUSE_READY);
                CHECK(p.admission==ref.admission);
                CHECK(p.position_seed_rows==ref.position_seed_rows && tr.position_seed_rows==ref.position_seed_rows);
                CHECK(p.velocity_seed_rows==ref.velocity_seed_rows && tr.velocity_seed_rows==ref.velocity_seed_rows);
                const bool seeded=warm && ref.admission==D6_REUSE_READY;
                CHECK(ref.position_seed_rows==(seeded?(1u<<ref.count)-1:0));
                CHECK(ref.velocity_seed_rows==(restart?ref.position_seed_rows:0));
                if(pair && tick>1)CHECK(ref.admission==D6_REUSE_READY);
                for(unsigned i=0;i<ref.count;++i){
                    const auto& src=ref.diag[i];const auto& z=tr.rows[i];
                    const auto& row=kernels.rows[i];
                    CHECK(row.calls==positions+velocities && row.position_calls==positions && row.velocity_calls==velocities);
                    CHECK(row.kernel==unsigned(scaled?D6R_SCALED:stored?D6R_STORED:D6R_NATIVE));
                    const double initialP=seeded?ref.candidate.position[i]:0;
                    const double initialV=restart?(seeded?ref.candidate.velocity[i]:0):src.position_impulse;
                    pSeeds+=initialP!=0;vSeeds+=restart && initialV!=0;
                    distinct+=seeded && restart && initialP!=initialV;
                    compare("position_initial",i,initialP,z.position_initial);
                    compare("velocity_initial",i,initialV,z.velocity_initial);
                    compare("position_rhs",i,src.position_rhs,z.position_rhs,2e-5*std::abs(src.position_rhs)+1e-32);
                    compare("velocity_rhs",i,src.velocity_rhs,z.velocity_rhs,2e-5*std::abs(src.velocity_rhs)+1e-32);
                    compare("position_total",i,src.position_impulse,z.position_total);
                    compare("velocity_total",i,src.velocity_impulse,z.velocity_total);
                    compare("position_source",i,ref.source_position[i],snapshot.map.source[1][i]);
                    compare("velocity_source",i,ref.source_velocity[i],snapshot.map.source[2][i]);
                    compare("lower",i,src.lower,z.lower,0);
                    compare("upper",i,src.upper,z.upper,0);
                    if(cap){
                        const float limit=(i?1.f:2.f)*(d.limits_are_forces?dt:1.f);
                        CHECK(src.upper==limit && src.lower==-limit && std::abs(src.velocity_impulse)==limit);
                        ++limits;
                    }
                    if(scene==SmallLoad){
                        CHECK(src.velocity_impulse==0x1p-19f && z.velocity_total==0x1p-19);
                        ++small;
                    }
                    ++rows;
                }
                vector("position_linear",vec(state.position_linear),vec(tr.position_linear[1]));
                vector("position_angular",vec(state.position_angular),vec(tr.position_angular[1]));
                vector("final_linear",vec(state.final_linear),vec(tr.final_linear[1]));
                vector("final_angular",vec(state.final_angular),vec(tr.final_angular[1]));
                vector("writeback_linear",vec(state.linear),b.getLinearVelocity());
                vector("writeback_angular",vec(state.angular),b.getAngularVelocity());
                vector("translation",vec(state.pose.p),b.getCenterOfMassPosition());
                vector("integrate_once",before+vec(tr.position_linear[1])*dt,b.getCenterOfMassPosition());
                for(int col=0;col<3;++col)vector("basis",vec(state.basis[col]),b.getCenterOfMassTransform().getBasis().getColumn(col),3*col);
                // Original feedback uses body A's sign and a joint-space torque.
                // The V2 generic feedback is measured at body A's COM.
                auto fa=vec(result.force[0]),ta=vec(result.torque[0]);
                vector("feedback_force",vec(ref.feedback.force),fa);
                vector("feedback_torque",vec(ref.feedback.torque),ta-vec(snapshot.plan.source.body0_world_offset).cross(fa));
                if(cap)CHECK(fa.y()==0 && b.getLinearVelocity().y()!=0);
                if(pair && tick==1){
                    CHECK(std::abs(state.position_linear.x-state.final_linear.x)>.5);
                    if(!scaled)witness[mode]=tr.final_linear[1][0];
                    ++biased;
                }
                ++frames;
            }
            OK(host.destroy(w,j));OK(sim.untrack(id));sim.removeRigidBody(&b);OK(sim.unbind());
        }catch(...){
            char error[512]{};
            if(o.last_error(original,error,sizeof error)==D6_OK && *error)std::fprintf(stderr,"worker %s\n",error);
            o.destroy(original);throw;
        }
        OK(o.destroy(original));++cases;
    }
};
}
int main(int argc,char** argv)try{
    CHECK(argc==4);void* lib=dlopen(argv[2],RTLD_NOW|RTLD_LOCAL);
    if(!lib)throw std::runtime_error(dlerror());
    Test test;Runtime worker,local;
    worker.start(reinterpret_cast<D6XQueryFn>(dlsym(lib,D6X_ENTRY)),argv[1]);local.start(d6x_host_query,argv[1]);
    OK(worker.api.extension(worker.session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof test.o,&test.o));
    OK(local.api.extension(local.session,D6X_EXT_HOST,D6X_ABI_V2,sizeof test.host,&test.host));
    OK(local.api.extension(local.session,D6K_EXT_HOST,D6K_ABI_V2,sizeof test.k,&test.k));
    OK(local.api.extension(local.session,D6R_EXT_HOST,D6R_ABI_V2,sizeof test.r,&test.r));
    OK(local.api.extension(local.session,D6C_EXT_HOST,D6C_ABI_V2,sizeof test.c,&test.c));
    OK(local.api.extension(local.session,D6T_EXT_HOST,D6T_ABI_V2,sizeof test.t,&test.t));
    CHECK(test.c.scalar_bytes==sizeof(btScalar) && test.o.scalar_bytes==4);
    test.csv=std::fopen(argv[3],"w");CHECK(test.csv);
    std::fprintf(test.csv,"scene,bytes,restart,warm,stored,step,field,index,worker,host,absolute_error,tolerance,pass\n");
    for(mode=0;mode<8;++mode)for(scene=Coupled;scene<=SmallLoad;++scene){
        // Cold restart for a scaled non-contact group is outside the
        // original solver contract. Small-load fixture isolates restart.
        if(scene==Scaled && (mode&1) && !(mode&2))continue;
        if(scene==SmallLoad && !(mode&1))continue;
        test.run(worker.session,local.session);
    }
    for(int m=0;m<8;m+=2)CHECK(std::abs(test.witness[m]-test.witness[m+1])>.25);
    CHECK(test.cases==34 && test.frames==124 && test.biased==14 && test.small==4 && test.limits==128);
    CHECK(test.pSeeds && test.vSeeds && test.distinct);
    CHECK(!std::ferror(test.csv) && !std::fclose(test.csv));
    local.stop();worker.stop();CHECK(!dlclose(lib));
    std::printf("PHASE ORACLE host=%zu modes=8 cases=%u frames=%u rows=%u fields=%u exact=%u failed=%u pSeeds=%u vSeeds=%u distinct=%u biased=%u caps=%u tiny=%u\n",
            sizeof(btScalar),test.cases,test.frames,test.rows,test.fields,test.exact,test.failed,
            test.pSeeds,test.vSeeds,test.distinct,test.biased,test.limits,test.small);
    CHECK(!test.failed);return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"phase oracle %s mode=%u step=%u %s\n",
        scene<=SmallLoad?names[scene]:"summary",mode,tick,e.what());return 1;
}
