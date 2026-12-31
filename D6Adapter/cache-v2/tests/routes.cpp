// End-to-end tests of automatic caching. The observer never supplies a seed.
#include <d6c/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) do{auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::string(#x)+" code "+std::to_string(rc_)+" line "+std::to_string(__LINE__));}while(0)
using H=D6XHandle;
D6XApiV2 api{};
D6XHostV2 host{};
D6KHostV2 k{};
D6CHostV2 cache{};
H session=0;
FILE* report=nullptr;
constexpr btScalar dt=btScalar(1./128);
constexpr D6XStepV2 step{D6X_ABI_V2,sizeof(D6XStepV2),1,0,dt};
int route,cpu,native,shuffle,scaled,split,flags,observe,frame;
unsigned worlds=0,seeds[5]{},rejected=0;
bool near(double x,double y){return std::abs(x-y)<2e-6;}

struct Watch final:btSolverHooks {
    const btTypedConstraint *joint=nullptr,*point=nullptr,*fixed=nullptr;
    int backend=0,prepared=0,before=0,after=0;
    unsigned participants=0;
    double a=0,b=0,initial=0,last=0;
    btSolverRowKey identify(const btTypedConstraint& x,int i) override {
        unsigned id=&x==joint?1:&x==point?2:&x==fixed?3:0;
        return id?btSolverRowKey(id,unsigned(i)+1):btSolverRowKey();
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& rows) override {
        if(e.kind!=BT_HOOK_PREPARED && e.kind!=BT_HOOK_BEFORE && e.kind!=BT_HOOK_AFTER)return true;
        for(int i=0;i<rows.size();++i){
            btSolverRowSample x;
            if(!rows.read(i,x) || x.key.owner<1 || x.key.owner>3)return false;
            // A is endpoint zero of every joint. Observe it before any row
            // runs, even if a Bullet row precedes the first D6 TGS sweep.
            if(e.kind==BT_HOOK_BEFORE){
                if(!participants)a=x.velocity[0].x();
                participants|=1u<<x.key.owner;
            }
            if(x.key.owner!=1)continue;
            if(e.backend!=backend || x.source!=0)return false;
            if(e.kind==BT_HOOK_PREPARED)++prepared;
            if(e.kind==BT_HOOK_BEFORE){
                if(!before){initial=x.impulse;b=x.velocity[1].x();}
                else if(x.impulse!=last)return false; // no second application at the phase boundary
                ++before;
            }
            if(e.kind==BT_HOOK_AFTER){last=x.impulse;++after;}
        }
        return true;
    }
};

std::vector<double> run(){
    const bool tgs=route==2 || route==4,bullet=route!=2,physx=route!=1;
    const bool single=route==1 && !split;
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    const btVector3 one(1,1,1),zero(0,0,0);
    btRigidBody a(1,nullptr,&shape,one),b(2,nullptr,&shape,one);
    btRigidBody n(1,nullptr,&shape,one),f(1,nullptr,&shape,one);
    btPoint2PointConstraint point(a,n,zero,zero);
    btPhysXFixedConstraint fixed(a,f,btTransform::getIdentity(),btTransform::getIdentity());
    d6x::World sim(&dispatcher,&broad,&cfg);
    H w=0,ha=0,hb=0,joint=0;
    OK(sim.bind(w));
    sim.setGravity(zero);
    sim.setTgsIterations(2,1);
    sim.setTgsNativeFloatArithmetic(native!=0);
    if(cpu){btPhysXCpuSceneSettings s;s.m_enabled=true;CHECK(sim.getContactRouting().setCpuSceneSettings(s).isOk());}
    auto& si=sim.getSolverInfo();
    si.m_solverMode=shuffle?SOLVER_RANDMIZE_ORDER:0;
    si.m_numIterations=split?3:1;
    si.m_splitImpulse=false;si.m_leastSquaresResidualThreshold=-1;
    btTransform start=btTransform::getIdentity();
    start.setOrigin(btVector3(1./256,0,0));
    b.setCenterOfMassTransform(start);b.setInterpolationWorldTransform(start);
    b.setLinearVelocity(btVector3(-.125,0,0));
    for(auto* rb:{&a,&b,&n,&f}){
        if((rb==&n && !bullet) || (rb==&f && !physx))continue;
        rb->setFlags(0);rb->setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(rb,1,0);
    }
    OK(sim.track(a,ha));OK(sim.track(b,hb));
    D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
    D6XJointV2 q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.id=22;q.backend=tgs?D6X_TGS:D6X_PGS;
    q.bodies[0]=ha;q.bodies[1]=hb;
    q.frame_space[0]=q.frame_space[1]=D6X_FRAME_COM;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
    q.desc=input.desc;q.desc.preprocessing=D6_PRE_LEGACY;q.desc.limits_are_forces=1;
    auto& drive=q.desc.axis[0];
    drive.drive={32,128,8,0,unsigned(!shuffle)};drive.target_velocity=8;
    auto& scale=q.desc.mass_scale;
    if(scaled){scale.linear0=.5f;scale.linear1=1.5f;}
    OK(k.create(session,w,&q,sizeof q,route==1 && split?2:0,&joint));
    auto* selected=sim.getConstraint(0);
    if(bullet)OK(d6::addBulletPGS(sim,point,true));
    if(physx)OK(d6::addPhysXTGS(sim,fixed,true));
    D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,unsigned(flags),scaled?unsigned(D6_REUSE_ALLOW_SCALED):0u};
    if(flags)OK(cache.configure(w,joint,&opt,sizeof opt));
    std::vector<double> state;
    double history=0;
    for(frame=0;frame<4;++frame){
        const bool changed=tgs && frame==2;
        if(changed)sim.setTgsIterations(4,1);
        const double va=a.getLinearVelocity().x(),vb=b.getLinearVelocity().x();
        Watch watch;watch.joint=selected;watch.point=&point;watch.fixed=&fixed;
        watch.backend=tgs?BT_HOOK_TGS:BT_HOOK_SI;
        D6KTraceV2 trace{};
        if(observe==2)CHECK(btStepWithSolverHooks(sim,watch,dt,1,dt)==1);
        else if(observe==1)OK(k.step(w,&step,sizeof step,&joint,1,&trace,sizeof trace,1));
        else OK(host.step(w,&step,sizeof step));
        for(auto* rb:{&a,&b,&n,&f})if(rb->isInWorld()){
            auto& pose=rb->getCenterOfMassTransform();
            for(auto v:{pose.getOrigin(),pose.getBasis()[0],pose.getBasis()[1],pose.getBasis()[2],
                        rb->getLinearVelocity(),rb->getAngularVelocity()})
                for(int i=0;i<3;++i){CHECK(std::isfinite(v[i]));state.push_back(v[i]);}
        }
        if(!flags)continue;
        D6CReportV2 d{};D6CSnapshotV2 s{};
        if(flags&D6C_CACHE){
            OK(cache.report(w,joint,&d,sizeof d));
            CHECK(d.route==unsigned(route) && d.backend==q.backend);
        }else{
            CHECK(cache.report(w,joint,&d,sizeof d)==D6X_NO_SAMPLE);
            d.admission=d.capture=D6_REUSE_NO_HISTORY;
        }
        OK(cache.snapshot(w,joint,&s,sizeof s));
        const auto& m=s.map;
        CHECK(m.active_count==1 && m.source_count==1 && m.active_to_backend[0]==0);
        CHECK(bool(s.context.flags&D6_REUSE_SINGLE_STAGE)==single);
        CHECK(m.phases&(single?D6P_SINGLE:D6P_POSITION));
        if(flags&D6C_CACHE)CHECK(bool(m.phases&D6P_VELOCITY)==bool(!single && d.velocity_iterations));
        for(int p=0;p<3;++p)if(m.phases&(1u<<p)){
            CHECK(near(m.source[p][0],s.plan.weights[0][0]*m.active[p][0]));
            CHECK(near(m.filtered[p][0],s.plan.active.rows[0].flags&D6_OUTPUT_FORCE?m.source[p][0]:0));
        }
        const bool ready=frame && !changed && (flags&D6C_CACHE);
        const bool apply=ready && (flags&D6C_APPLY);
        const double expected=apply?history:0;
        const double total=m.active[single?0:1][0];
        const double finalTotal=m.active[m.phases&D6P_VELOCITY?2:single?0:1][0];
        std::fprintf(report,"%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%d,%d,%u,%u,%u,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g\n",
            route,cpu,native,shuffle,scaled,split,flags,observe,frame,d.had_history,d.admission,d.capture,
            d.position_seed_rows,d.velocity_seed_rows,m.phases,history,d.seed[0],total,finalTotal,
            watch.initial,observe==2?watch.a-va:0,observe==2?watch.b-vb:0);
        if(flags&D6C_CACHE){
            CHECK(d.capture==D6_REUSE_READY);
            CHECK(d.admission==(!frame?D6_REUSE_NO_HISTORY:changed?D6_REUSE_SOLVER_POLICY_CHANGED:D6_REUSE_READY));
            if(changed)++rejected;
            if(ready){
                CHECK(d.had_history && d.candidate.count==1);
                CHECK(near(single?d.candidate.velocity[0]:d.candidate.position[0],history));
            }
        }
        CHECK(std::abs(total)>1e-5 && std::abs(total)<=8*dt+2e-6);
        CHECK(near(d.seed[0],expected) && d.nonzero_seed_rows==unsigned(apply));
        CHECK(d.position_seed_rows==unsigned(apply && !single) && d.velocity_seed_rows==unsigned(apply && single));
        if(observe==1)CHECK(near(trace.map.final_total[0],finalTotal));
        if(observe==2){
            CHECK(watch.prepared==1 && watch.before>0 && watch.after==watch.before);
            CHECK(watch.participants==(2u|(bullet?4u:0u)|(physx?8u:0u)));
            CHECK(near(watch.initial,expected) && near(watch.last,finalTotal));
            CHECK(near(watch.a-va,expected*scale.linear0));
            CHECK(near(watch.b-vb,-expected*scale.linear1*.5));
            if(apply)++seeds[route];
        }
        history=total;
    }
    if(physx)sim.removeConstraint(&fixed);
    if(bullet)sim.removeConstraint(&point);
    OK(host.destroy(w,joint));OK(sim.untrack(ha));OK(sim.untrack(hb));
    for(auto* rb:{&a,&b,&n,&f})if(rb->isInWorld())sim.removeRigidBody(rb);
    OK(sim.unbind());++worlds;
    return state;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);report=std::fopen(argv[2],"w");CHECK(report);
    std::fprintf(report,"route,cpu,native_float,randomized,scaled,three_si_iterations,flags,observer,frame,history,admission,capture,position_seeds,velocity_seeds,phases,previous,seed,total,final,observed_seed,delta_a,delta_b\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    for(route=1;route<=4;++route)for(cpu=0;cpu<=(route!=1);++cpu)for(native=0;native<=(route!=1);++native)
    for(shuffle=0;shuffle<2;++shuffle)for(scaled=0;scaled<2;++scaled)for(split=0;split<2;++split){
        flags=observe=0;const auto plain=run();
        for(int policy:{1,3,7}){
            flags=policy;observe=0;const auto automatic=run();
            if(!(flags&D6C_APPLY))CHECK(plain==automatic);
            for(observe=1;observe<=2;++observe)CHECK(run()==automatic);
        }
    }
    CHECK(worlds==1040 && rejected && seeds[1] && seeds[2] && seeds[3] && seeds[4]);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(report) && !std::fclose(report));
    std::printf("CACHE ROUTES PASS worlds=%u observed_seeds=%u/%u/%u/%u budget_rejections=%u\n",
        worlds,seeds[1],seeds[2],seeds[3],seeds[4],rejected);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"route=%d cpu=%d native=%d shuffle=%d scaled=%d split=%d flags=%d observer=%d frame=%d: %s\n",
        route,cpu,native,shuffle,scaled,split,flags,observe,frame,e.what());
    return 1;
}
