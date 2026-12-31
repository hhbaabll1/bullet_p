// Observe the real SI pool without selecting a kernel or supplying any seed.
// A -- external D6 -- B -- Bullet P2P -- C, all masses one, COM anchors.
#include <d6m/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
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
D6RHostV2 kernels{};
D6CHostV2 cache{};
D6THostV2 phases{};
H session=0;
FILE* out=nullptr;
constexpr double dt=1./128;
constexpr D6XStepV2 step{D6X_ABI_V2,sizeof(D6XStepV2),1,0,dt};
int mode,frame,policy;
bool shortRun=false;
unsigned worlds=0,scans=0,singleSeeds=0,posSeeds=0,velSeeds=0,coldApply=0;
bool closeTo(double a,double b){return std::abs(a-b)<2e-6;}

struct Sample {
    btSolverEvent event{};
    btSolverRowSample d,p;
    bool nativeFirst=false;
};
struct Observer final : btSolverHooks {
    const btTypedConstraint *d6=nullptr,*native=nullptr;
    std::vector<Sample> samples;
    btSolverRowKey identify(const btTypedConstraint& c,int i) override {
        return {&c==d6?1u:&c==native?2u:3u,unsigned(i)+1};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& rows) override {
        if(e.backend!=BT_HOOK_SI || e.interleaved || rows.size()!=4 || e.dt!=dt)return false;
        Sample s;s.event=e;
        unsigned seen=0;
        for(int i=0;i<rows.size();++i){
            btSolverRowSample r;
            if(!rows.read(i,r) || r.source<0 || r.key.row!=unsigned(r.source+1))return false;
            if(r.key.owner==1 && r.source==0){s.d=r;seen|=1u;}
            else if(r.key.owner==2 && r.source<3){
                seen|=2u<<r.source;
                if(!r.source){s.p=r;s.nativeFirst=i==0;}
                else if(r.impulse!=0)return false;
            }else return false;
        }
        if(seen!=15)return false;
        samples.push_back(s);
        return true;
    }
};
struct Call {
    H world;
    D6TOptionsV2 opts;
    static int invoke(void* opaque){
        auto& a=*static_cast<Call*>(opaque);
        auto rc=mode<0?host.step(a.world,&step,sizeof step):
            phases.step(a.world,&a.opts,sizeof a.opts,&step,sizeof step);
        return rc==D6_OK?1:-1;
    }
};

std::vector<double> run(){
    const bool paired=mode>=0,restart=paired && (mode&1),warm=!paired || (mode&2);
    const bool stored=paired?bool(mode&4):mode==-1;
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    const btVector3 one(1,1,1),zero(0,0,0);
    btRigidBody a(1,nullptr,&shape,one),b(1,nullptr,&shape,one),c(1,nullptr,&shape,one);
    btPoint2PointConstraint point(b,c,zero,zero);
    btJointFeedback feedback{};
    point.setJointFeedback(&feedback);
    d6x::World sim(&dispatcher,&broad,&config);
    H w=0,ha=0,hb=0,j=0;
    OK(sim.enablePgsCache());
    OK(sim.bind(w));sim.setGravity(zero);
    auto& si=sim.getSolverInfo();
    si.m_solverMode=0;si.m_splitImpulse=false;si.m_numIterations=shortRun?1:5;
    si.m_leastSquaresResidualThreshold=-1;
    for(auto* body:{&a,&b,&c}){
        body->setFlags(0);body->setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(body,1,0);
    }
    OK(sim.track(a,ha));OK(sim.track(b,hb));
    D6InputV1 defaults{};OK(api.defaults(session,&defaults,sizeof defaults));
    D6XJointV2 q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.backend=D6X_PGS;q.id=12;
    q.bodies[0]=ha;q.bodies[1]=hb;
    q.frame_space[0]=q.frame_space[1]=D6X_FRAME_COM;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
    q.desc=defaults.desc;q.desc.preprocessing=D6_PRE_LEGACY;q.desc.limits_are_forces=1;
    q.desc.axis[0].drive={32,128,8,0,1};q.desc.axis[0].target_velocity=8;
    OK(k.create(session,w,&q,sizeof q,0,&j));
    auto* owner=sim.getConstraint(0);
    OK(d6::addBulletPGS(sim,point,true));
    OK(kernels.set_stored(w,stored));
    D6COptionsV2 options{D6C_ABI_V2,sizeof options,unsigned(policy),0};
    OK(cache.configure(w,j,&options,sizeof options));
    Call call{w,{D6T_ABI_V2,sizeof(D6TOptionsV2),3,2,D6T_NATIVE,0}};
    if(shortRun)call.opts.position_iterations=call.opts.velocity_iterations=1;
    if(restart)call.opts.flags|=D6T_RESTART;
    if(warm)call.opts.flags|=D6T_WARM;
    std::vector<double> trajectory;
    double previousP=0,previousV=0;
    for(frame=0;frame<2;++frame){
        const bool apply=frame && warm && (policy&D6C_APPLY);
        const double va=a.getLinearVelocity().x(),vb=b.getLinearVelocity().x(),vc=c.getLinearVelocity().x();
        const double xa=a.getCenterOfMassPosition().x(),xb=b.getCenterOfMassPosition().x(),xc=c.getCenterOfMassPosition().x();
        Observer watch;watch.d6=owner;watch.native=&point;
        CHECK(btRunWithSolverHooks(sim,watch,Call::invoke,&call)==1);
        CHECK(si.m_numIterations==(shortRun?1:5) && !si.m_splitImpulse && !si.m_solverMode);
        unsigned at=0;
        auto read=[&](int kind)->const Sample&{
            CHECK(at<watch.samples.size());
            const auto& s=watch.samples[at++];
            CHECK(s.event.kind==kind && s.event.group==watch.samples.front().event.group);
            const auto& d=s.d;const auto& p=s.p;
            CHECK(d.linear[0].x()==1 && d.linear[1].x()==-1 && p.linear[0].x()==1 && p.linear[1].x()==-1);
            CHECK(d.lower==-8*dt && d.upper==8*dt);
            const double da=d.impulse,db=p.impulse-da,dc=-p.impulse;
            CHECK(closeTo(d.deltaVelocity[0].x(),da) && closeTo(d.deltaVelocity[1].x(),db));
            CHECK(closeTo(p.deltaVelocity[0].x(),db) && closeTo(p.deltaVelocity[1].x(),dc));
            CHECK(closeTo(d.velocity[0].x(),va+da) && closeTo(d.velocity[1].x(),vb+db));
            CHECK(closeTo(p.velocity[0].x(),vb+db) && closeTo(p.velocity[1].x(),vc+dc));
            CHECK(closeTo(d.velocity[0].x()+d.velocity[1].x()+p.velocity[1].x(),va+vb+vc));
            return s;
        };
        const auto& prep=read(BT_HOOK_PREPARED);
        CHECK(prep.d.impulse==0 && prep.p.impulse==0);
        double d=0,p=0,pEnd=0,pNative=0,initial[2]{};
        for(int pass=0;pass<(paired?2:1);++pass){
            const int phase=paired?(pass?BT_HOOK_VELOCITY:BT_HOOK_POSITION):BT_HOOK_SINGLE;
            const auto& start=read(BT_HOOK_PHASE);
            CHECK(start.event.phase==phase && !start.event.iteration);
            if(!pass)d=apply?(paired?previousP:previousV):0;
            else if(restart){d=apply?previousV:0;p=0;}
            CHECK(closeTo(start.d.impulse,d) && closeTo(start.p.impulse,p));
            initial[pass]=start.d.impulse;
            for(int i=0;i<(shortRun?1:(paired?(pass?2:3):5));++i){
                const auto& before=read(BT_HOOK_BEFORE);
                const auto& after=read(BT_HOOK_AFTER);
                CHECK(before.event.phase==phase && after.event.phase==phase);
                CHECK(before.event.iteration==i && after.event.iteration==i);
                CHECK(closeTo(before.d.impulse,d) && closeTo(before.p.impulse,p));
                const double expectedRhs=pass?(vc-vb)*prep.p.diagonal:double(prep.p.rhs);
                CHECK(closeTo(after.p.rhs,expectedRhs) && after.p.cfm==prep.p.cfm && after.p.diagonal==prep.p.diagonal);
                // Unit masses and no CFM. The native X row sees only D6's
                // current total if it was already visited on this sweep.
                const double seenD=before.nativeFirst?d:double(after.d.impulse);
                CHECK(closeTo(after.p.impulse,expectedRhs+.5*seenD));
                d=after.d.impulse;p=after.p.impulse;
                CHECK(std::abs(d)==8*dt);
                std::fprintf(out,"%d,%d,%d,%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                    int(shortRun),mode,policy,frame,phase,i,double(before.d.impulse),d,double(before.p.impulse),p,
                    double(before.d.deltaVelocity[1].x()),double(before.p.deltaVelocity[0].x()),
                    double(after.d.deltaVelocity[1].x()),double(after.p.deltaVelocity[0].x()));
                ++scans;
            }
            if(!pass){pEnd=d;pNative=p;}
        }
        const auto& last=read(BT_HOOK_WRITEBACK);
        CHECK(at==watch.samples.size() && d==last.d.impulse && p==last.p.impulse && (shortRun || std::abs(p)>1e-5));
        CHECK(closeTo(a.getLinearVelocity().x(),va+d) && closeTo(b.getLinearVelocity().x(),vb-d+p));
        CHECK(closeTo(c.getLinearVelocity().x(),vc-p) && closeTo(va+vb+vc,0));
        CHECK(closeTo(a.getCenterOfMassPosition().x(),xa+dt*(va+pEnd)));
        CHECK(closeTo(b.getCenterOfMassPosition().x(),xb+dt*(vb-pEnd+pNative)));
        CHECK(closeTo(c.getCenterOfMassPosition().x(),xc+dt*(vc-pNative)));
        CHECK(closeTo(feedback.m_appliedForceBodyA.x()*dt,p) && closeTo(feedback.m_appliedForceBodyB.x()*dt,-p));
        D6XJointInfoV2 info{};OK(host.info(w,j,&info,sizeof info));
        CHECK(info.feedback_valid && info.prepare_calls==unsigned(frame+1));
        CHECK(closeTo(info.force[0][0]*dt,d) && closeTo(info.force[1][0]*dt,-d));
        D6RTraceV2 kr{};OK(kernels.read(w,j,&kr,sizeof kr));
        CHECK(kr.count==1 && kr.rows[0].kernel==unsigned(stored?D6R_STORED:D6R_NATIVE));
        CHECK(kr.rows[0].calls==(shortRun?(paired?2:1):5) && kr.rows[0].total==d);
        D6TTraceV2 t{};
        if(paired){
            OK(phases.read(w,j,&t,sizeof t));
            CHECK(t.count==1 && t.integrated==3 && t.stored==unsigned(stored));
            CHECK(t.rows[0].position_initial==initial[0] && t.rows[0].velocity_initial==initial[1]);
            CHECK(t.rows[0].position_total==pEnd && t.rows[0].velocity_total==d);
            CHECK(t.position_seed_rows==unsigned(apply) && t.velocity_seed_rows==unsigned(apply && restart));
        }
        D6CReportV2 report{};D6CSnapshotV2 snap{};
        if(policy&D6C_CACHE){
            OK(cache.report(w,j,&report,sizeof report));
            CHECK(report.route==D6X_ROUTE_1 && report.capture==D6_REUSE_READY);
            CHECK(report.admission==(frame?D6_REUSE_READY:D6_REUSE_NO_HISTORY));
            CHECK(report.nonzero_seed_rows==unsigned(apply));
            CHECK(report.position_seed_rows==unsigned(apply && paired));
            CHECK(report.velocity_seed_rows==unsigned(apply && (!paired || restart)));
            CHECK(report.seed[0]==initial[0]);
            if(apply){if(paired){++posSeeds;if(restart)++velSeeds;}else ++singleSeeds;}
            if(frame && !warm && (policy&D6C_APPLY))++coldApply;
        }else CHECK(cache.report(w,j,&report,sizeof report)==D6X_NO_SAMPLE);
        if(policy&D6C_SNAPSHOT){
            OK(cache.snapshot(w,j,&snap,sizeof snap));
            CHECK(snap.map.active_count==1 && snap.map.active[paired?2:0][0]==d);
            if(paired)CHECK(snap.map.active[1][0]==pEnd);
        }else CHECK(cache.snapshot(w,j,&snap,sizeof snap)==D6X_NO_SAMPLE);
        previousP=pEnd;previousV=d;
        for(auto* body:{&a,&b,&c}){
            trajectory.push_back(body->getLinearVelocity().x());
            trajectory.push_back(body->getCenterOfMassPosition().x());
        }
        trajectory.push_back(info.force[0][0]);trajectory.push_back(feedback.m_appliedForceBodyA.x());
    }
    sim.removeConstraint(&point);
    OK(host.destroy(w,j));OK(sim.untrack(ha));OK(sim.untrack(hb));
    for(auto* body:{&a,&b,&c})sim.removeRigidBody(body);
    OK(sim.unbind());++worlds;
    return trajectory;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"short,mode,cache,frame,phase,iteration,d6_before,d6_after,point_before,point_after,b_d6_before,b_point_before,b_d6_after,b_point_after\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof kernels,&kernels));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    // -2/-1 are ordinary SI without/with StoredImpulseDelta. In 0..7 the
    // bits select restart, two-stage warm start and stored delta respectively.
    for(int budget=0;budget<2;++budget)for(mode=-2;mode<8;++mode){
        shortRun=budget;
        policy=0;const auto plain=run();
        for(int flags:{1,3,7}){
            policy=flags;const auto result=run();
            if(flags!=7 || (mode>=0 && !(mode&2)))CHECK(result==plain);
        }
    }
    CHECK(worlds==80 && scans==544 && singleSeeds==4 && posSeeds==8 && velSeeds==4 && coldApply==8);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("MODE1 SEEDS PASS worlds=%u scans=%u single=%u position=%u velocity=%u cold_apply=%u\n",
        worlds,scans,singleSeeds,posSeeds,velSeeds,coldApply);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"mode=%d policy=%d frame=%d %s\n",mode,policy,frame,e.what());
    return 1;
}
