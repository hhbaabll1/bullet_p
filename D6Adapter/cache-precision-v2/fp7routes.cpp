// Precision cache through all four live routes. Never supply a synthetic seed.
// Compare the saved history to an actual first-iteration observation and to
// independently sampled prepared-row totals. The D6-only endpoint B has no
// other source of delta velocity before the first D6 row update.
#include <d6w/host.h>
#include <d6k/host.h>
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
D6WHostV2 warm{};
D6JHostV2 j{};
unsigned policy=0;
unsigned retained[4][5]{}, exactSeed=0, checkedDelta=0;
H session=0;
FILE* report=nullptr;
constexpr btScalar dt=btScalar(1./128);
constexpr D6XStepV2 step{D6X_ABI_V2,sizeof(D6XStepV2),1,0,dt};
int route,scaled,split,capped,flags,observe,frame;
unsigned worlds=0,seeds[5]{},rejected=0;
bool near(double x,double y) {
    return std::abs(x-y)<(sizeof(btScalar)==4 || policy==D6J_SOURCE32?5.e-6:1.e-12);
}
double historyValue(double x){return policy==D6J_SOURCE32?double(float(x)):x;}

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
    const btScalar massB=btScalar(2.+std::ldexp(1.,-29));
    btRigidBody a(1,nullptr,&shape,one),b(massB,nullptr,&shape,one);
    btRigidBody n(1,nullptr,&shape,one),f(1,nullptr,&shape,one);
    btPoint2PointConstraint point(a,n,zero,zero);
    btPhysXFixedConstraint fixed(a,f,btTransform::getIdentity(),btTransform::getIdentity());
    d6x::World sim(&dispatcher,&broad,&cfg);
    H w=0,ha=0,hb=0,joint=0;
    OK(sim.bind(w));
    sim.setGravity(zero);
    sim.setTgsIterations(2,1);
    sim.setTgsNativeFloatArithmetic(false);
    auto& si=sim.getSolverInfo();
    si.m_solverMode=0;
    si.m_numIterations=split?3:1;
    si.m_splitImpulse=false;si.m_leastSquaresResidualThreshold=-1;
    btTransform start=btTransform::getIdentity();
    start.setOrigin(btVector3(1./256,0,0));
    b.setCenterOfMassTransform(start);b.setInterpolationWorldTransform(start);
    b.setLinearVelocity(btVector3(btScalar(-.125-std::ldexp(1.,-31)),0,0));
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
    drive.drive={32,128,capped?8.f:2048.f,0,unsigned(!scaled)};
    drive.target_velocity=8;
    auto& scale=q.desc.mass_scale;
    if(scaled){scale.linear0=.5f;scale.linear1=1.5f;}
    OK(j.create(session,w,&q,sizeof q,route==1 && split?2:0,policy,&joint));
    auto* selected=sim.getConstraint(0);
    if(bullet)OK(d6::addBulletPGS(sim,point,true));
    if(physx)OK(d6::addPhysXTGS(sim,fixed,true));
    D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,unsigned(flags),scaled?unsigned(D6_REUSE_ALLOW_SCALED):0u};
    if(flags)OK(warm.configure(w,joint,&opt,sizeof opt));
    if(observe==2 && !tgs)OK(j.capture(w,joint,1));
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
        OK(cache.report(w,joint,&d,sizeof d));
        CHECK(d.route==unsigned(route) && d.backend==q.backend);
        D6WTraceV2 t{};
        OK(warm.read(w,joint,&t,sizeof t));
        CHECK(t.policy==policy && t.cache_bytes==(policy==D6J_SOURCE32?4u:8u));
        CHECK(t.count==1 && t.source_count==1);
        OK(cache.snapshot(w,joint,&s,sizeof s));
        const auto& m=s.map;
        CHECK(m.active_count==1 && m.source_count==1 && m.active_to_backend[0]==0);
        CHECK(bool(s.context.flags&D6_REUSE_SINGLE_STAGE)==single);
        CHECK(t.phases==m.phases && (m.phases&(single?D6P_SINGLE:D6P_POSITION)));
        if(flags&D6C_CACHE)CHECK(bool(m.phases&D6P_VELOCITY)==bool(!single && d.velocity_iterations));
        for(int p=0;p<3;++p)if(m.phases&(1u<<p)){
            CHECK(s.plan.weights[0][0]==1);
            CHECK(t.source[p][0]==t.active[p][0]);
            CHECK(t.filtered[p][0]==((s.plan.active.rows[0].flags&D6_OUTPUT_FORCE)?t.active[p][0]:0));
            CHECK(m.active[p][0]==float(t.active[p][0]));
            CHECK(m.source[p][0]==float(t.source[p][0]));
            CHECK(m.filtered[p][0]==float(t.filtered[p][0]));
        }
        const bool ready=frame && !changed && (flags&D6C_CACHE);
        const bool apply=ready && (flags&D6C_APPLY);
        const double expected=apply?history:0;
        const unsigned slot=single?1u:0u;
        const double total=t.active[single?0:1][0];
        const double finalTotal=t.active[m.phases&D6P_VELOCITY?2:single?0:1][0];
        const bool low=apply && expected!=double(float(expected));
        std::fprintf(report,"%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d\n",
            policy,route,scaled,split,capped,flags,observe,frame,d.admission,d.capture,history,
            t.candidate[slot][0],t.seed[slot][0],total,finalTotal,watch.initial,
            observe==2?watch.a-va:0,observe==2?watch.b-vb:0,int(low));
        CHECK(d.capture==D6_REUSE_READY);
        CHECK(d.admission==(!frame?D6_REUSE_NO_HISTORY:changed?D6_REUSE_SOLVER_POLICY_CHANGED:D6_REUSE_READY));
        if(changed)++rejected;
        if(ready){
            CHECK(d.had_history && d.candidate.count==1);
            CHECK(t.candidate[slot][0]==history);
            CHECK((single?d.candidate.velocity[0]:d.candidate.position[0])==float(history));
        }
        CHECK(std::isfinite(total) && std::abs(total)<=drive.drive.force_limit*dt+2e-6);
        CHECK(t.seed[slot][0]==expected && t.seed[1-slot][0]==0 && d.seed[0]==expected);
        CHECK(d.nonzero_seed_rows==unsigned(expected!=0));
        CHECK(d.position_seed_rows==unsigned(apply && !single) && d.velocity_seed_rows==unsigned(apply && single));
        if(observe==1){
            CHECK(historyValue(trace.map.final_total[0])==finalTotal);
            CHECK(historyValue(trace.rows[0].position_impulse)==total);
        }
        if(observe==2){
            CHECK(watch.prepared==1 && watch.before>0 && watch.after==watch.before);
            CHECK(watch.participants==(2u|(bullet?4u:0u)|(physx?8u:0u)));
            CHECK(watch.initial==expected && historyValue(watch.last)==finalTotal);
            CHECK(near(watch.a-va,expected*scale.linear0));
            CHECK(near(watch.b-vb,-expected*scale.linear1*b.getInvMass()));
            if(!tgs){
                D6JSampleV2 first{};
                OK(j.read(w,joint,0,&first,sizeof first));
                CHECK(first.index==0 && first.call==0 && first.input.previous==expected);
                const double db=historyValue(historyValue(-historyValue(b.getInvMass())*scale.linear1)*expected);
                CHECK(first.input.delta_linear[1][0]==db);
                if(apply && expected!=0)++checkedDelta;
            }
            if(apply && expected!=0){
                ++seeds[route];++exactSeed;
                if(low)++retained[policy][route];
            }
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
    std::fprintf(report,"policy,route,scaled,split,capped,flags,observer,frame,admission,capture,previous,candidate,seed,total,final,observed_seed,delta_a,delta_b,retained_low_bits\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof j,&j));
    OK(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof warm,&warm));
    unsigned last=sizeof(btScalar)==4?D6J_SOURCE32:D6J_HOST64;
    for(policy=D6J_SOURCE32;policy<=last;++policy){
        for(route=1;route<=4;++route)for(capped=0;capped<2;++capped)
        for(scaled=0;scaled<2;++scaled)for(split=0;split<2;++split){
            flags=observe=0;const auto plain=run();
            flags=D6C_SNAPSHOT|D6C_CACHE;
            CHECK(run()==plain);
            flags|=D6C_APPLY;
            const auto automatic=run();
            for(observe=1;observe<=2;++observe)CHECK(run()==automatic);
        }
        auto& n=retained[policy];
        std::printf("FP7 LOW policy=%u retained=%u/%u/%u/%u\n",policy,n[1],n[2],n[3],n[4]);
        if(policy==D6J_SOURCE32)CHECK(!(n[1]+n[2]+n[3]+n[4]));
        else CHECK(n[1]+n[3]>0 && n[2]+n[4]>0);
    }
    CHECK(worlds==160*last && rejected && checkedDelta && seeds[1] && seeds[2] && seeds[3] && seeds[4]);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(report) && !std::fclose(report));
    std::printf("FP7 ROUTES PASS width=%zu worlds=%u observed_seeds=%u/%u/%u/%u exact=%u exact_dv=%u budget_rejections=%u\n",
        sizeof(btScalar),worlds,seeds[1],seeds[2],seeds[3],seeds[4],exactSeed,checkedDelta,rejected);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"policy=%u route=%d scaled=%d split=%d capped=%d flags=%d observer=%d frame=%d: %s\n",
        policy,route,scaled,split,capped,flags,observe,frame,e.what());
    return 1;
}
