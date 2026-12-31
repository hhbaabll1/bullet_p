// Four unit masses, no rotation, no external loads.
// F -- migrated Fixed (TGS) -- A -- external D6 (SI) -- B -- Bullet P2P -- C
// Observe both solver pools independently. The observer never edits a row.
#include <d6i/host.h>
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
#define OK(x) do{auto code_=(x);if(code_!=D6_OK)throw std::runtime_error(std::string(#x)+" status "+std::to_string(code_)+" line "+std::to_string(__LINE__));}while(0)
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
const D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,dt};
int mode,frame,policy,fixture,sweep;
unsigned worlds=0,scans=0,singleSeeds=0,posSeeds=0,velSeeds=0,coldApply=0,distinct=0;
bool near(double x,double y){return std::abs(x-y)<5e-6;}

struct Sample {
    btSolverEvent e{};
    btSolverRowSample d,p,t;
    bool pointFirst=false;
};
struct Watch final:btSolverHooks {
    const btTypedConstraint *d6=nullptr,*point=nullptr,*fixed=nullptr;
    std::vector<Sample> log;
    btSolverRowKey identify(const btTypedConstraint& c,int i) override {
        return {&c==d6?1u:&c==point?2u:&c==fixed?3u:4u,unsigned(i)+1};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& rows) override {
        const bool si=e.backend==BT_HOOK_SI;
        if(!e.interleaved || rows.size()!=(si?4:6) || e.dt!=dt)return false;
        if(e.kind!=BT_HOOK_BEFORE && e.kind!=BT_HOOK_AFTER)return true;
        Sample s;s.e=e;
        unsigned mask=0;
        for(int i=0;i<rows.size();++i){
            btSolverRowSample x;if(!rows.read(i,x))return false;
            if(x.source<0 || x.key.row!=unsigned(x.source+1))return false;
            if(si && x.key.owner==1 && !x.source){s.d=x;mask|=1;}
            else if(si && x.key.owner==2 && x.source<3){
                mask|=2u<<x.source;
                if(!x.source){s.p=x;s.pointFirst=!i;}
                else if(x.impulse!=0)return false;
            }else if(!si && x.key.owner==3){
                if(btFabs(x.linear[0].x())>.9){s.t=x;mask|=16;}
            }else return false;
        }
        if(mask!=(si?15u:16u))return false;
        log.push_back(s);return true;
    }
};
struct Call {
    H w;
    D6TOptionsV2 o;
    static int invoke(void* opaque){
        auto& a=*static_cast<Call*>(opaque);
        const auto rc=phases.step(a.w,&a.o,sizeof a.o,&step,sizeof step);
        if(rc!=D6_OK)std::fprintf(stderr,"interleaved status %d\n",int(rc));
        return rc==D6_OK?1:-1;
    }
};

std::vector<double> run(){
    const bool single=mode<0,restart=!single && (mode&1),warm=single || (mode&2);
    const bool stored=single?mode==-1:bool(mode&4);
    const unsigned P=single?0:3,V=single?1:2,tP=single?1:P,tV=V;
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    const btVector3 one(1,1,1),zero(0,0,0);
    btRigidBody a(1,nullptr,&shape,one),b(1,nullptr,&shape,one),c(1,nullptr,&shape,one),f(1,nullptr,&shape,one);
    btPoint2PointConstraint point(b,c,zero,zero);
    btJointFeedback feedback{};point.setJointFeedback(&feedback);
    const auto identity=btTransform::getIdentity();
    btPhysXFixedConstraint fixed(a,f,identity,identity);
    d6x::World sim(&dispatcher,&broad,&config);
    H w=0,ha=0,hb=0,j=0;
    OK(sim.enablePgsCache());OK(sim.bind(w));sim.setGravity(zero);
    sim.setTgsIterations(tP,tV);sim.setTgsNativeFloatArithmetic(false);
    auto& si=sim.getSolverInfo();
    si.m_solverMode=0;si.m_splitImpulse=false;si.m_numIterations=int(P+V);
    si.m_leastSquaresResidualThreshold=-1;
    for(auto* body:{&a,&b,&c,&f}){
        body->setFlags(0);body->setActivationState(DISABLE_DEACTIVATION);
        if(fixture && (body==&b || body==&c)){
            auto x=identity;x.setOrigin(btVector3(.03125,0,0));
            body->setCenterOfMassTransform(x);body->setInterpolationWorldTransform(x);
        }
        sim.addRigidBody(body,1,0);
    }
    b.setLinearVelocity(btVector3(.125,0,0));
    c.setLinearVelocity(btVector3(-.375,0,0));
    f.setLinearVelocity(btVector3(.25,0,0));
    OK(sim.track(a,ha));OK(sim.track(b,hb));
    D6InputV1 defaults{};OK(api.defaults(session,&defaults,sizeof defaults));
    D6XJointV2 q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.backend=D6X_PGS;q.id=13;
    q.bodies[0]=ha;q.bodies[1]=hb;
    q.frame_space[0]=q.frame_space[1]=D6X_FRAME_COM;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
    q.desc=defaults.desc;q.desc.preprocessing=D6_PRE_LEGACY;q.desc.limits_are_forces=1;
    if(fixture)q.desc.axis[0].motion=D6_LOCKED;
    else {q.desc.axis[0].drive={32,128,8,0,1};q.desc.axis[0].target_velocity=8;}
    OK(k.create(session,w,&q,sizeof q,0,&j));
    auto* owner=sim.getConstraint(0);
    OK(d6::addBulletPGS(sim,point,true));OK(d6::addPhysXTGS(sim,fixed,true));
    OK(kernels.set_stored(w,stored));
    D6COptionsV2 options{D6C_ABI_V2,sizeof options,unsigned(policy),0};
    OK(cache.configure(w,j,&options,sizeof options));
    Call call{w,{D6T_ABI_V2,sizeof(D6TOptionsV2),P,V,unsigned(D6T_NATIVE)|unsigned(D6T_INTERLEAVED),0}};
    if(restart)call.o.flags|=D6T_RESTART;
    if(warm)call.o.flags|=D6T_WARM;
    std::vector<double> trajectory;
    double previousP=0,previousV=0;
    for(frame=0;frame<2;++frame){
        const bool apply=frame && warm && (policy&D6C_APPLY);
        const double va=a.getLinearVelocity().x(),vb=b.getLinearVelocity().x();
        const double vc=c.getLinearVelocity().x(),vf=f.getLinearVelocity().x();
        double xa=a.getCenterOfMassPosition().x(),xb=b.getCenterOfMassPosition().x();
        double xc=c.getCenterOfMassPosition().x(),xf=f.getCenterOfMassPosition().x();
        Watch watch;watch.d6=owner;watch.point=&point;watch.fixed=&fixed;
        CHECK(btRunWithSolverHooks(sim,watch,Call::invoke,&call)==1);
        CHECK(sim.getInterleavedIterationCount()==int(P+V));
        CHECK(si.m_numIterations==int(P+V) && !si.m_splitImpulse && !si.m_solverMode);
        size_t at=0;
        auto take=[&](int backend,int kind,int phase)->const Sample&{
            CHECK(at<watch.log.size());
            const auto& s=watch.log[at++];
            CHECK(s.e.iteration==sweep && s.e.backend==backend && s.e.kind==kind && s.e.phase==phase);
            return s;
        };
        const double first=apply?(single?previousV:previousP):0;
        double d=first,p=0,t=0,position=0,velocityInitial=first;
        // t is the TGS contribution to A, not the unsigned row total.
        // It remains in the SI pool at restart, together with the P2P total.
        auto checkSI=[&](const Sample& s){
            CHECK(s.d.linear[0].x()==1 && s.d.linear[1].x()==-1);
            CHECK(s.p.linear[0].x()==1 && s.p.linear[1].x()==-1);
            if(!fixture)CHECK(s.d.lower==-8*dt && s.d.upper==8*dt);
            CHECK(near(s.d.impulse,d) && near(s.p.impulse,p));
            CHECK(near(s.d.deltaVelocity[0].x(),d+t) && near(s.d.deltaVelocity[1].x(),p-d));
            CHECK(near(s.p.deltaVelocity[0].x(),p-d) && near(s.p.deltaVelocity[1].x(),-p));
            CHECK(near(s.d.velocity[0].x(),va+d+t) && near(s.d.velocity[1].x(),vb-d+p));
            CHECK(near(s.p.velocity[0].x(),vb-d+p) && near(s.p.velocity[1].x(),vc-p));
        };
        for(sweep=0;sweep<int(tP+tV);++sweep){
            const int phase=sweep<int(tP)?BT_HOOK_POSITION:BT_HOOK_VELOCITY;
            if(sweep<int(P+V)){
                const int siPhase=single?BT_HOOK_SINGLE:phase;
                if(!single && sweep==int(P)){
                    if(restart)d=apply?previousV:0;
                    velocityInitial=d;
                }
                const auto& before=take(BT_HOOK_SI,BT_HOOK_BEFORE,siPhase);
                checkSI(before);
                const auto& after=take(BT_HOOK_SI,BT_HOOK_AFTER,siPhase);
                if(siPhase==BT_HOOK_VELOCITY)CHECK(near(before.p.rhs,(vc-vb)*.5));
                CHECK(before.p.cfm==0 && before.p.diagonal==.5);
                // Independently solve the single native X row in actual SI order.
                CHECK(near(after.p.impulse,before.p.rhs+.5*(before.pointFirst?d:after.d.impulse)));
                d=after.d.impulse;p=after.p.impulse;
                checkSI(after);
                if(!fixture)CHECK(std::abs(d)==8*dt);
                if(siPhase==BT_HOOK_POSITION)position=d;
                std::fprintf(out,"%d,%d,%d,%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                    fixture,mode,policy,frame,siPhase,sweep,double(before.d.impulse),d,
                    double(before.p.impulse),p,t,double(before.d.deltaVelocity[0].x()),
                    double(before.d.deltaVelocity[1].x()),double(before.p.deltaVelocity[0].x()));
                ++scans;
            }
            const auto& start=take(BT_HOOK_TGS,BT_HOOK_BEFORE,phase).t;
            CHECK(near(start.velocity[0].x(),va+d+t) && near(start.velocity[1].x(),vf-t));
            CHECK(near(start.linear[0].x()*start.impulse,t));
            const auto& end=take(BT_HOOK_TGS,BT_HOOK_AFTER,phase).t;
            t=end.linear[0].x()*end.impulse;
            CHECK(near(end.velocity[0].x(),va+d+t) && near(end.velocity[1].x(),vf-t));
            if(phase==BT_HOOK_POSITION){
                xa+=(va+d+t)*dt/tP;xb+=(vb-d+p)*dt/tP;
                xc+=(vc-p)*dt/tP;xf+=(vf-t)*dt/tP;
            }
        }
        CHECK(at==watch.log.size());
        CHECK(near(a.getLinearVelocity().x(),va+d+t) && near(b.getLinearVelocity().x(),vb-d+p));
        CHECK(near(c.getLinearVelocity().x(),vc-p) && near(f.getLinearVelocity().x(),vf-t));
        CHECK(near(va+vb+vc+vf,0));
        CHECK(near(a.getCenterOfMassPosition().x(),xa) && near(b.getCenterOfMassPosition().x(),xb));
        CHECK(near(c.getCenterOfMassPosition().x(),xc) && near(f.getCenterOfMassPosition().x(),xf));
        CHECK(near(feedback.m_appliedForceBodyA.x()*dt,p) && near(feedback.m_appliedForceBodyB.x()*dt,-p));
        D6XJointInfoV2 info{};OK(host.info(w,j,&info,sizeof info));
        CHECK(info.feedback_valid && info.prepare_calls==unsigned(frame+1));
        CHECK(near(info.force[0][0]*dt,d) && near(info.force[1][0]*dt,-d));
        D6RTraceV2 kr{};OK(kernels.read(w,j,&kr,sizeof kr));
        CHECK(kr.count==1 && kr.rows[0].kernel==unsigned(stored?D6R_STORED:D6R_NATIVE));
        CHECK(kr.rows[0].calls==P+V && kr.rows[0].total==d);
        D6TTraceV2 tr{};OK(phases.read(w,j,&tr,sizeof tr));
        CHECK(tr.count==1 && tr.stored==unsigned(stored) && tr.flags==call.o.flags);
        CHECK(tr.position_iterations==P && tr.velocity_iterations==V);
        CHECK(near(tr.rows[0].velocity_initial,velocityInitial) && tr.rows[0].velocity_total==d);
        if(!single)CHECK(near(tr.rows[0].position_initial,first) && tr.rows[0].position_total==position);
        CHECK(tr.position_seed_rows==unsigned(apply && !single));
        CHECK(tr.velocity_seed_rows==unsigned(apply && (single || restart)));
        D6CReportV2 report{};D6CSnapshotV2 snap{};
        if(policy&D6C_CACHE){
            OK(cache.report(w,j,&report,sizeof report));
            CHECK(report.route==D6X_ROUTE_3A && report.capture==D6_REUSE_READY);
            CHECK(bool(report.context.flags&D6_REUSE_SINGLE_STAGE)==single);
            CHECK(report.admission==(frame?D6_REUSE_READY:D6_REUSE_NO_HISTORY));
            CHECK(report.nonzero_seed_rows==unsigned(apply));
            CHECK(report.position_seed_rows==tr.position_seed_rows && report.velocity_seed_rows==tr.velocity_seed_rows);
            CHECK(near(report.seed[0],first));
            if(frame)CHECK(near(single?report.candidate.velocity[0]:report.candidate.position[0],single?previousV:previousP));
            if(apply){
                CHECK(std::abs(first)>1e-5);
                if(single)++singleSeeds;
                else {
                    ++posSeeds;
                    if(restart){
                        ++velSeeds;
                        CHECK(near(report.candidate.velocity[0],previousV));
                        if(fixture && std::abs(previousV)>1e-5 && !near(previousP,previousV))++distinct;
                    }
                }
            }
            if(frame && !warm && (policy&D6C_APPLY))++coldApply;
        }else CHECK(cache.report(w,j,&report,sizeof report)==D6X_NO_SAMPLE);
        if(policy&D6C_SNAPSHOT){
            OK(cache.snapshot(w,j,&snap,sizeof snap));
            CHECK(snap.map.active_count==1 && snap.map.active[single?0:2][0]==float(d));
            if(!single)CHECK(snap.map.active[1][0]==float(position));
        }else CHECK(cache.snapshot(w,j,&snap,sizeof snap)==D6X_NO_SAMPLE);
        previousP=position;previousV=d;
        for(auto* body:{&a,&b,&c,&f}){
            trajectory.push_back(body->getLinearVelocity().x());
            trajectory.push_back(body->getCenterOfMassPosition().x());
        }
        trajectory.push_back(info.force[0][0]);trajectory.push_back(feedback.m_appliedForceBodyA.x());
    }
    sim.removeConstraint(&fixed);sim.removeConstraint(&point);
    OK(host.destroy(w,j));OK(sim.untrack(ha));OK(sim.untrack(hb));
    for(auto* body:{&a,&b,&c,&f})sim.removeRigidBody(body);
    OK(sim.unbind());++worlds;
    return trajectory;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"fixture,mode,cache,frame,phase,iteration,d6_before,d6_after,point_before,point_after,tgs_a,delta_a,delta_b,point_delta_b\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof kernels,&kernels));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    for(fixture=0;fixture<2;++fixture)for(mode=-2;mode<8;++mode){
        policy=0;const auto plain=run();
        for(int flags:{1,3,7}){
            policy=flags;const auto result=run();
            if(flags!=7 || (mode>=0 && !(mode&2)))CHECK(result==plain);
        }
    }
    CHECK(worlds==80 && scans==672 && singleSeeds==4 && posSeeds==8 && velSeeds==4 && coldApply==8);
    CHECK(distinct==2);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("CROSS SEEDS PASS worlds=%u scans=%u single=%u position=%u velocity=%u cold_apply=%u distinct=%u\n",
        worlds,scans,singleSeeds,posSeeds,velSeeds,coldApply,distinct);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"cross seeds fixture=%d mode=%d policy=%d frame=%d sweep=%d %s\n",fixture,mode,policy,frame,sweep,e.what());
    return 1;
}
