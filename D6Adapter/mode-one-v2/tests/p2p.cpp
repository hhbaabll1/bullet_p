// Compare the frozen original's registered P2P bridge against a *real*
// btPoint2PointConstraint beside an external D6 inside the host SI pool.
#include <d6m/host.h>
#include <d6x/host.hpp>
#include <d6x/original.h>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <dlfcn.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

namespace {
using H=D6XHandle;
constexpr float dt=1.f/128;
constexpr unsigned pos=3,vel=2;
unsigned mode=0,frame=0,offset=0;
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

// Identify by object address, then by the hook's logical row index.
// Never inject a seed or override a kernel from this observer.
struct Observe final:btSolverHooks {
    btTypedConstraint *point=nullptr,*external=nullptr;
    unsigned setup=0,phases=0,begins[3]{},ends[3]{};
    btSolverRowSample initial[3],first[3][3],last[3][3];
    btSolverRowKey identify(const btTypedConstraint& p,int i) override {
        return {&p==point?1u:&p==external?2u:0u,unsigned(i)+1};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b) override {
        if(e.kind==BT_HOOK_PHASE)++phases;
        if(e.kind!=BT_HOOK_PREPARED && e.kind!=BT_HOOK_BEFORE && e.kind!=BT_HOOK_AFTER)return true;
        if(b.size()!=4 || e.backend!=BT_HOOK_SI || e.interleaved)return false;
        const int phase=e.phase;
        if(e.kind==BT_HOOK_PREPARED)++setup;
        else {
            if(phase<1 || phase>2)return false;
            auto& count=e.kind==BT_HOOK_BEFORE?begins[phase]:ends[phase];
            if(int(count++)!=e.iteration)return false;
        }
        unsigned mask=0;
        for(int i=0;i<4;++i){
            btSolverRowSample s;
            if(!b.read(i,s))return false;
            if(s.key.owner==2){if(s.source!=0)return false;mask|=8;continue;}
            int j=s.source;
            if(s.key.owner!=1 || j<0 || j>=3)return false;
            mask|=1u<<j;
            if(e.kind==BT_HOOK_PREPARED)initial[j]=s;
            else if(e.kind==BT_HOOK_AFTER)last[phase][j]=s;
            else if(e.iteration==0)first[phase][j]=s;
            else if(s.impulse!=last[phase][j].impulse)return false;
        }
        return mask==15;
    }
};
struct Driver {
    D6THostV2& t;
    H world;
    D6TOptionsV2 opt;
    D6XStepV2 tick{D6X_ABI_V2,sizeof(D6XStepV2),1,0,dt};
    static int advance(void* x){
        auto& d=*static_cast<Driver*>(x);
        auto rc=d.t.step(d.world,&d.opt,sizeof d.opt,&d.tick,sizeof d.tick);
        if(rc!=D6_OK)std::fprintf(stderr,"native pair refused, status=%d\n",int(rc));
        return rc==D6_OK?1:-1;
    }
};

struct Test {
    D6XOriginalV2 o{};
    D6XHostV2 host{};
    D6KHostV2 k{};
    D6CHostV2 c{};
    D6RHostV2 r{};
    D6THostV2 t{};
    FILE* csv=nullptr;
    unsigned frames=0,fields=0,equal=0,failed=0,rejected=0,pWarm=0,vWarm=0,transfer=0;
    void compare(const char* name,int i,double x,double y,double tol=2e-5){
        const double diff=std::abs(x-y);
        bool pass=std::isfinite(x)&&std::isfinite(y)&&diff<=tol;
        ++fields;equal+=x==y;
        if(!pass && ++failed<=12)
            std::fprintf(stderr,"offset=%u mode=%u step=%u %s[%d] %.17g vs %.17g\n",offset,mode,frame,name,i,x,y);
        std::fprintf(csv,"%zu,%u,%u,%u,%u,%u,%s,%d,%.17g,%.17g,%.17g,%.17g,%d\n",
            sizeof(btScalar),offset,mode&1,(mode>>1)&1,mode>>2,frame,name,i,x,y,diff,tol,int(pass));
    }
    void vector(const char* name,btVector3 a,btVector3 b,int start=0,double tol=2e-5){
        for(int i=0;i<3;++i)compare(name,start+i,a[i],b[i],tol);
    }
    void run(H worker,H local,bool raw=false){
        const bool restart=mode&1,warm=mode&2,stored=mode&4;
        D6OWorld cfg{};D6OBody a{};D6OJoint joint{};
        OK(o.defaults(&cfg,sizeof cfg,&a,sizeof a,&joint,sizeof joint));
        cfg.solver_mode=0;cfg.position_iterations=pos;cfg.velocity_iterations=vel;cfg.iterations=pos+vel;
        cfg.erp=.25f;cfg.flags=(restart?D6O_RESTART:0)|(warm?D6O_WARM:0)|(stored?D6O_STORED:0);
        D6OBody b=a;a.id=5;b.id=6;
        a.pose.p.x=1.f/64;b.linear.x=.375f;
        D6OJoint point=joint;
        joint.id=23;joint.bodies[1]=a.id;joint.disable_collision=1;
        joint.options=D6O_SNAPSHOT|D6O_CACHE|D6O_FEEDBACK;
        joint.desc.preprocessing=D6_PRE_LEGACY;joint.desc.axis[0].motion=D6_LOCKED;
        point.id=24;point.bodies[0]=a.id;point.bodies[1]=b.id;
        point.kind=raw?D6O_NATIVE_P2P:D6O_P2P;point.options=raw?0:D6O_SNAPSHOT;
        point.disable_collision=1;
        if(offset){
            point.pivot[0].y=.125f;point.pivot[1].y=-.125f;b.pose.p.y=.25f;
            point.damping=.625f;point.use_world_erp=0;point.erp=.5f;point.clamp=.75f;
        }
        H original=0;
        OK(o.create(worker,&cfg,sizeof cfg,&original));
        try{
            OK(o.add_body(original,&a,sizeof a));OK(o.add_body(original,&b,sizeof b));
            OK(o.add_joint(original,&joint,sizeof joint));OK(o.add_joint(original,&point,sizeof point));
            D6OStep os{D6X_ABI_V2,sizeof os,dt,dt,0,0};
            if(raw){
                D6OStats stats{};char msg[512]{};
                auto rc=o.step(original,&os,sizeof os,&stats,sizeof stats);
                CHECK(rc==D6_SOURCE_REJECTED || rc==D6_INVALID);
                OK(o.last_error(original,msg,sizeof msg));
                CHECK(std::strstr(msg,"mixed joint group"));
                OK(o.destroy(original));++rejected;return;
            }

            btDefaultCollisionConfiguration config;
            btCollisionDispatcher dispatcher(&config);
            btDbvtBroadphase broad;
            btSphereShape sphere(a.dimensions.x);
            btRigidBody A(a.mass,nullptr,&sphere,vec(a.inertia)),B(b.mass,nullptr,&sphere,vec(b.inertia));
            btJointFeedback feedback{};
            btPoint2PointConstraint p(A,B,vec(point.pivot[0]),vec(point.pivot[1]));
            p.m_setting.m_damping=point.damping;p.m_setting.m_impulseClamp=point.clamp;
            if(!point.use_world_erp)p.setParam(BT_CONSTRAINT_ERP,point.erp);
            p.setJointFeedback(&feedback);
            d6x::World sim(&dispatcher,&broad,&config);
            H w=0,id=0,j=0;OK(sim.bind(w));sim.setGravity(vec(cfg.gravity));
            auto& info=sim.getSolverInfo();
            info.m_splitImpulse=false;info.m_solverMode=0;info.m_numIterations=pos+vel;
            info.m_erp=cfg.erp;info.m_leastSquaresResidualThreshold=-1;
            auto add=[&](btRigidBody& rb,const D6OBody& body){
                rb.setFlags(body.gyro);rb.setActivationState(DISABLE_DEACTIVATION);
                btTransform start=btTransform::getIdentity();start.setOrigin(vec(body.pose.p));
                rb.setCenterOfMassTransform(start);rb.setInterpolationWorldTransform(start);
                rb.setLinearVelocity(vec(body.linear));rb.setAngularVelocity(vec(body.angular));
                sim.addRigidBody(&rb,body.group,body.mask);
            };
            add(A,a);add(B,b);OK(sim.track(A,id));
            D6XJointV2 q{};
            q.version=D6X_ABI_V2;q.size=sizeof q;q.backend=D6X_PGS;q.id=joint.id;q.desc=joint.desc;
            q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
            q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;q.bodies[1]=id;
            OK(k.create(local,w,&q,sizeof q,0,&j));
            auto* ext=sim.getConstraint(0);
            OK(d6::addBulletPGS(sim,p,true));
            OK(r.set_stored(w,stored));
            D6COptionsV2 cache{D6C_ABI_V2,sizeof cache,warm?7u:3u,0};
            OK(c.configure(w,j,&cache,sizeof cache));
            Driver d{t,w,{D6T_ABI_V2,sizeof(D6TOptionsV2),pos,vel,D6T_NATIVE,0}};
            if(restart)d.opt.flags|=D6T_RESTART;
            if(warm)d.opt.flags|=D6T_WARM;
            for(frame=1;frame<=(offset?1u:4u);++frame){
                D6OChange f{};f.version=D6X_ABI_V2;f.size=sizeof f;f.id=b.id;f.action=D6O_FORCE;
                f.linear.x=float(frame+3);
                if(offset)f.angular.z=2;
                OK(o.change(original,&f,sizeof f));B.applyCentralForce(vec(f.linear));B.applyTorque(vec(f.angular));
                D6OStats stats{};OK(o.step(original,&os,sizeof os,&stats,sizeof stats));
                CHECK(stats.completed==1 && stats.total==frame && stats.position_phases==1 && stats.velocity_phases==1);
                D6OResult ref{},bridge{};
                OK(o.result(original,joint.id,&ref,sizeof ref));OK(o.result(original,point.id,&bridge,sizeof bridge));
                CHECK(bridge.rows_valid && bridge.count==3 && bridge.p2p_valid && bridge.p2p.substep==frame);
                CHECK(ref.rows_valid && ref.count==1 && ref.cache_valid && ref.feedback_valid);
                Observe obs;obs.point=&p;obs.external=ext;
                CHECK(btRunWithSolverHooks(sim,obs,Driver::advance,&d)==1);
                CHECK(obs.setup==1 && obs.phases==2 && obs.begins[1]==pos && obs.ends[1]==pos);
                CHECK(obs.begins[2]==vel && obs.ends[2]==vel);
                D6TTraceV2 tr{};D6CReportV2 report{};D6XJointInfoV2 state{};
                OK(t.read(w,j,&tr,sizeof tr));OK(c.report(w,j,&report,sizeof report));OK(host.info(w,j,&state,sizeof state));
                CHECK(tr.count==1 && tr.integrated==2 && tr.stored==unsigned(stored));
                CHECK(state.feedback_valid && state.completed==frame && state.prepare_calls==frame);
                CHECK(tr.position_seed_rows==ref.position_seed_rows && tr.velocity_seed_rows==ref.velocity_seed_rows);
                CHECK(report.admission==ref.admission && report.capture==ref.capture);
                CHECK(tr.position_seed_rows==unsigned(warm && frame>1));
                CHECK(tr.velocity_seed_rows==unsigned(warm && restart && frame>1));
                pWarm+=tr.position_seed_rows;vWarm+=tr.velocity_seed_rows;
                auto& row=tr.rows[0];auto& src=ref.diag[0];
                compare("d6_pos_rhs",0,src.position_rhs,row.position_rhs);
                compare("d6_vel_rhs",0,src.velocity_rhs,row.velocity_rhs);
                compare("d6_pos_in",0,ref.position_seed_rows?ref.candidate.position[0]:0,row.position_initial);
                compare("d6_vel_in",0,restart?(ref.velocity_seed_rows?ref.candidate.velocity[0]:0):src.position_impulse,row.velocity_initial);
                compare("d6_pos_out",0,src.position_impulse,row.position_total);
                compare("d6_vel_out",0,src.velocity_impulse,row.velocity_total);
                // Compare forces at the same impulse tolerance as the row checks.
                vector("d6_force",vec(ref.feedback.force),vec(state.force[0]),0,2e-5/dt);
                for(int axis=0;axis<3;++axis){
                    const auto& z=bridge.diag[axis];
                    const auto& saved=obs.initial[axis];
                    btScalar speed=0;
                    for(int k=0;k<2;++k)speed+=saved.linear[k].dot(saved.velocity[k])+saved.angular[k].dot(saved.spin[k]);
                    compare("p2p_response",axis,z.response,1./saved.diagonal);
                    compare("p2p_speed",axis,z.initial_speed,speed);
                    compare("p2p_pos_rhs",axis,z.position_rhs,obs.first[1][axis].rhs);
                    compare("p2p_vel_rhs",axis,z.velocity_rhs,obs.first[2][axis].rhs);
                    compare("p2p_pos_out",axis,z.position_impulse,obs.last[1][axis].impulse);
                    compare("p2p_vel_out",axis,z.velocity_impulse,obs.last[2][axis].impulse);
                    CHECK(obs.first[1][axis].impulse==0);
                    CHECK(obs.first[2][axis].impulse==(restart?0:obs.last[1][axis].impulse));
                    if(offset)CHECK(saved.upper==point.clamp && saved.lower==-point.clamp);
                }
                const auto& p2p=bridge.p2p;
                vector("p2p_force",vec(p2p.force[0]),feedback.m_appliedForceBodyA,0,2e-5/dt);
                vector("p2p_force",vec(p2p.force[1]),feedback.m_appliedForceBodyB,3,2e-5/dt);
                vector("p2p_torque",vec(p2p.torque[0]),feedback.m_appliedTorqueBodyA,0,2e-5/dt);
                vector("p2p_torque",vec(p2p.torque[1]),feedback.m_appliedTorqueBodyB,3,2e-5/dt);
                if(frame==1){
                    CHECK(std::abs(bridge.diag[0].position_rhs-bridge.diag[0].velocity_rhs)>.1);
                    CHECK(std::abs(row.velocity_total)>.001 && std::abs(obs.last[2][0].impulse)>.001);
                    CHECK(std::abs(feedback.m_appliedForceBodyA.x())>.01);
                    if(offset)CHECK(std::abs(feedback.m_appliedTorqueBodyA.z())>.001);
                    ++transfer;
                }
                for(int i=0;i<2;++i){
                    D6OState body{};OK(o.state(original,i?b.id:a.id,&body,sizeof body));
                    CHECK(body.motion_valid && body.integrated && body.motion_substep==frame);
                    auto& rb=i?B:A;
                    vector("translation",vec(body.pose.p),rb.getCenterOfMassPosition(),3*i);
                    vector("linear",vec(body.linear),rb.getLinearVelocity(),3*i);
                    vector("angular",vec(body.angular),rb.getAngularVelocity(),3*i);
                    for(int col=0;col<3;++col)vector("basis",vec(body.basis[col]),rb.getCenterOfMassTransform().getBasis().getColumn(col),9*i+3*col);
                    if(!i){
                        vector("d6_motion",vec(body.position_linear),vec(tr.position_linear[1]));
                        vector("d6_final",vec(body.final_linear),vec(tr.final_linear[1]));
                    }
                }
                ++frames;
            }
            sim.removeConstraint(&p);OK(host.destroy(w,j));OK(sim.untrack(id));
            sim.removeRigidBody(&B);sim.removeRigidBody(&A);OK(sim.unbind());
        }catch(...){
            char msg[512]{};if(o.last_error(original,msg,sizeof msg)==D6_OK && *msg)std::fprintf(stderr,"original %s\n",msg);
            o.destroy(original);throw;
        }
        OK(o.destroy(original));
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
    std::fprintf(test.csv,"bytes,offset,restart,warm,stored,step,field,index,worker,host,absolute_error,tolerance,pass\n");
    test.run(worker.session,local.session,true);
    for(mode=0;mode<8;++mode)for(offset=0;offset<2;++offset)test.run(worker.session,local.session);
    CHECK(!std::ferror(test.csv) && !std::fclose(test.csv));
    local.stop();worker.stop();CHECK(!dlclose(lib));
    CHECK(test.frames==40 && test.transfer==16 && test.rejected==1 && test.pWarm==12 && test.vWarm==6);
    std::printf("NATIVE P2P host=%zu modes=8 cases=16 frames=%u transfer=%u rejected=%u pSeeds=%u vSeeds=%u fields=%u exact=%u failed=%u\n",
        sizeof(btScalar),test.frames,test.transfer,test.rejected,test.pWarm,test.vWarm,test.fields,test.equal,test.failed);
    CHECK(!test.failed);return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"native P2P mode=%u offset=%u step=%u %s\n",mode,offset,frame,e.what());return 1;
}
