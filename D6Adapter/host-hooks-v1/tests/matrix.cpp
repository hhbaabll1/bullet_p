// One host world at a time. No solver or velocity edits in the observer.
#include <array>
#include <cstring>
#include <cstdlib>
#include <vector>
#include <algorithm>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <d6adapter/world.hpp>
#include <d6adapter/advanced.h>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h>
#include <dlfcn.h>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <cmath>
#include <stdexcept>
#include <string>

namespace {
int probe_case=0,probe_frame=0;
bool observe=false;
using namespace d6;
#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__)); } while(0)
const btScalar dt=btScalar(1)/128;
const btVector3 z(0,0,0),unit(1,1,1);
std::ofstream frames,calls,events;
using Arm=void(*)(const D6PrepApiV1*,unsigned,unsigned);
Arm arm=nullptr;
unsigned (*counter)()=nullptr;
void nearLine(double x,double y,int line) {
    if(!(std::isfinite(x)&&std::abs(x-y)<.000003)){
        std::cerr<<"actual="<<x<<" expected="<<y<<" at "<<line<<'\n';
        throw std::runtime_error("solver state mismatch");
    }
}
#define closeTo(x,y) nearLine((x),(y),__LINE__)
struct ObservedWorld final : World {
    using World::World;
    int integrations=0;
    void integrateTransforms(btScalar step) override {
        ++integrations;
        World::integrateTransforms(step);
    }
};

struct Ticks {
    Joint* handle=nullptr;
    Backend other=Backend::PGS;
    bool ok=true;
    int starts=0,stops=0;
    static Ticks& get(btDynamicsWorld* w){return *static_cast<Ticks*>(w->getWorldUserInfo());}
    void checkHook() {
        D6CacheV1 cache={};D6PolicyPlanV1 plan={};
        const auto a=handle->lastPlan(plan),b=handle->lastImpulseSnapshot(cache);
        const auto c=handle->lastImpulseCache(cache),d=handle->setBackend(other);
        ok &= a==D6_BUSY && b==D6_BUSY && c==D6_BUSY && d==D6_BUSY;
    }
    static void pre(btDynamicsWorld* w,btScalar) {++get(w).starts;get(w).checkHook();}
    static void post(btDynamicsWorld* w,btScalar) {++get(w).stops;get(w).checkHook();}
};
struct Application {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    btSphereShape shape{.1f};
    btRigidBody a{1,nullptr,&shape,unit},b{1,nullptr,&shape,unit},c{1,nullptr,&shape,unit};
    btPoint2PointConstraint point{a,b,z,z};
    btPhysXFixedConstraint fixed{a,c,btTransform::getIdentity(),btTransform::getIdentity()};
    btJointFeedback reaction{};
    Ticks ticks;
    ObservedWorld w{&dispatcher,&broad,&cfg};
    Joint joint;
    ~Application() {
        if(joint.alive()) joint.destroy();
        while(w.getNumConstraints()) w.removeConstraint(w.getConstraint(0));
        for(auto* body:{&a,&b,&c}) if(body->isInWorld()) w.removeRigidBody(body);
    }
};
void builtinControl() {
    Application s;
    const auto id=btTransform::getIdentity();
    s.w.addRigidBody(&s.a,1,0);
    btPhysXD6Constraint d(id,s.a,id);
    CHECK(addPhysXTGS(s.w,d,true)==D6_OK);
    CHECK(s.w.stepSimulation(dt,1,dt)==1);
    s.w.removeConstraint(&d);
    std::cout<<"builtin control completed\n";
}
struct Case {
    std::string route;
    int mode,p,v,sign,reverse,native,load;
    bool failure;
};
struct Result {
    std::array<double,9> value{}; // reaction impulses and final x,v of A, B and C
    double velRes=0;
};
using Trajectory=std::array<Result,2>;
struct Observe final : btSolverHooks {
    struct Batch {
        btSolverEvent event;
        std::vector<btSolverRowSample> samples;
    };
    std::vector<Batch> stream;
    const btTypedConstraint *drive,*point,*fixed;
    int completions=0,lastSteps=0;
    bool ok=false,invalidOwner=false;
    Observe(const btTypedConstraint* a,const btTypedConstraint* b,const btTypedConstraint* c)
        : drive(a),point(b),fixed(c){}
    btSolverRowKey identify(const btTypedConstraint& owner,int source) override {
        const int id=&owner==drive?601:&owner==point?602:&owner==fixed?603:0;
        if(!id || source<0) invalidOwner=true;
        return btSolverRowKey(id,source+1);
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b) override {
        if(completions || !b.valid() || b.size()<=0 || b.size()>7)return false;
        stream.push_back({e,{}});
        auto& samples=stream.back().samples;
        for(int i=0;i<b.size();++i){
            btSolverRowSample r;
            if(!b.read(i,r))return false;
            samples.push_back(r);
        }
        return true;
    }
    void complete(bool success,int steps) override {
        ++completions;ok=success;lastSteps=steps;
    }
    void check(const Case& q,const Result& end,double seedMagnitude,
               const double* x0,const double* v0,const double* force) const {
        CHECK(!invalidOwner && ok && completions==1 && lastSteps==1);
        const bool tgs=q.route=="2"||q.route=="3B";
        const bool warm=!fixed && q.mode==2 && probe_frame==2;
        const int iterations=fixed?q.p+q.v:1;
        const int widths[2]={3*int(bool(point))+int(!tgs),6*int(bool(fixed))+int(tgs)};
        const unsigned active[2]={unsigned((point?(7u<<3):0)|(!tgs?1:0)),unsigned((fixed?(63u<<6):0)|(tgs?1:0))};
        // Reconstruct the shared A/B/C motion independently, using only the
        // first actual impulse, the solver's per-sweep totals and the loads.
        double v[3],x[3],totals[3][6]={};
        for(int k=0;k<3;k++){x[k]=x0[k];v[k]=v0[k]+force[k]*dt;}
        int before=0,count[2]={},phase[2]={-1,-1},waiting=-1;
        bool setup[2]={},done[2]={},changed[2]={};
        unsigned group[2]={};
        for(const auto& entry:stream){
            const auto& e=entry.event;
            const int bi=e.backend==BT_HOOK_SI?0:1;
            CHECK(e.backend==BT_HOOK_SI || e.backend==BT_HOOK_TGS);
            CHECK(widths[bi]>0 && int(entry.samples.size())==widths[bi]);
            CHECK(e.substep==1 && !done[bi] && e.dt==dt);
            CHECK(!bi || bool(e.nativeFloat)==bool(q.native));
            if(e.kind==BT_HOOK_PREPARED){
                CHECK(!setup[bi] && e.iteration==-1 && e.phase==BT_HOOK_SINGLE);
                setup[bi]=true;group[bi]=e.group;
            } else {
                CHECK(setup[bi] && e.group==group[bi]);
                if(e.kind==BT_HOOK_WRITEBACK){
                    CHECK(!changed[bi] && count[bi]==iterations && waiting==-1);
                    done[bi]=true;
                } else {
                    CHECK(e.iteration==count[bi] && e.iteration<iterations);
                    const int wanted=!fixed?BT_HOOK_SINGLE:
                        (e.iteration<q.p?BT_HOOK_POSITION:BT_HOOK_VELOCITY);
                    CHECK(e.phase==wanted);
                    switch(e.kind){
                    case BT_HOOK_PHASE:
                        CHECK(waiting==-1 && !changed[bi] && phase[bi]!=e.phase);
                        changed[bi]=true;phase[bi]=e.phase;break;
                    case BT_HOOK_BEFORE:
                        CHECK(waiting==-1 && phase[bi]==e.phase);
                        CHECK(bi==(!point?1:!fixed?0:before%2));
                        changed[bi]=false;waiting=bi;++before;break;
                    case BT_HOOK_AFTER:
                        CHECK(waiting==bi && phase[bi]==e.phase);
                        waiting=-1;++count[bi];break;
                    default: CHECK(false);
                    }
                }
            }
            unsigned seen=0;
            for(const auto& r:entry.samples){
                CHECK(r.key.owner>=601 && r.key.owner<=603);
                int k=int(r.key.owner-601),i=r.source;
                CHECK(i>=0 && i<(k==0?1:k==1?3:6) && r.key.row==uint64_t(i+1));
                const unsigned slot=1u<<((k==0?0:k==1?3:6)+i);
                CHECK((active[bi]&slot)!=0 && !(seen&slot));seen|=slot;
                CHECK(std::isfinite(r.impulse) && r.impulse>=r.lower && r.impulse<=r.upper);
                if(k==0){
                    closeTo(std::abs(r.linear[1].x()),1);
                    const double limit=dt*(q.load?512:8);
                    closeTo(r.lower,-limit);closeTo(r.upper,limit);
                }
                if(e.kind==BT_HOOK_PREPARED) {
                    if(warm && k==0){
                        closeTo(std::abs(double(r.impulse)),seedMagnitude);
                        if(!q.load)closeTo(r.impulse,-q.sign/16.);
                        v[0]-=r.impulse;
                    }else closeTo(r.impulse,0);
                    totals[k][i]=r.impulse;
                }else if(e.kind==BT_HOOK_AFTER){
                    const double delta=r.impulse-totals[k][i];
                    if(k==0)v[0]-=delta;
                    else if(i==0){v[0]+=delta;v[k]-=delta;}
                    else closeTo(delta,0);
                    totals[k][i]=r.impulse;
                }else closeTo(r.impulse,totals[k][i]);
                events<<probe_case<<','<<probe_frame<<','<<e.group<<','<<e.kind<<','<<e.backend
                      <<','<<e.phase<<','<<e.iteration<<','<<e.interleaved<<','<<e.nativeFloat
                      <<','<<r.key.owner<<','<<r.key.row<<','<<r.source<<','<<r.impulse
                      <<','<<r.lower<<','<<r.upper<<','<<r.velocity[0].x()<<','<<r.velocity[1].x()<<'\n';
            }
            CHECK(seen==active[bi]);
            if(e.kind==BT_HOOK_BEFORE || e.kind==BT_HOOK_AFTER){
                for(const auto& r:entry.samples){
                    int k=int(r.key.owner-601);
                    closeTo(r.velocity[k?0:1].x(),v[0]);
                    if(k)closeTo(r.velocity[1].x(),v[k]);
                }
                if(e.kind==BT_HOOK_AFTER && (!fixed || (bi==1 && e.phase==BT_HOOK_POSITION)))
                    for(int k=0;k<3;k++)x[k]+=v[k]*dt/(fixed?q.p:1);
            }
        }
        CHECK(done[0]==bool(point) && done[1]==bool(fixed));
        CHECK(before==iterations*(int(bool(point))+int(bool(fixed))));
        for(int k=0;k<3;k++){
            closeTo(-totals[k][0],end.value[k]);
            closeTo(x[k],end.value[k+3]);
            closeTo(v[k],end.value[k+6]);
        }
    }
};
Trajectory run(const Session& session,const Case& q,bool emit=true) {
    if(emit) ++probe_case;
    Trajectory data{};
    const bool point=q.route!="2", fixed=q.route!="1", tgs=q.route=="2"||q.route=="3B";
    const bool servo=q.load!=0;
    const int it=fixed?q.p+q.v:1;
    const auto backend=tgs?Backend::TGS:Backend::PGS;
    Application s;
    auto& w=s.w;
    s.ticks.handle=&s.joint;
    s.ticks.other=tgs?Backend::PGS:Backend::TGS;
    if(q.mode) {CHECK(w.enablePgsCache()==D6_OK); CHECK(w.enablePgsCache()==D6_BUSY);}
    w.setGravity(z);
    w.setTgsIterations(q.p,q.v);
    w.setTgsNativeFloatArithmetic(q.native!=0);
    w.getConstraintLifecycle().setSolverResidualReporting(true);
    w.setInternalTickCallback(Ticks::pre,&s.ticks,true);
    w.setInternalTickCallback(Ticks::post,&s.ticks,false);
    auto& si=w.getSolverInfo();
    si.m_numIterations=it; si.m_warmstartingFactor=1;
    si.m_solverMode&=~SOLVER_RANDMIZE_ORDER;
    if(q.mode==2) si.m_solverMode|=SOLVER_USE_WARMSTARTING;
    else si.m_solverMode&=~SOLVER_USE_WARMSTARTING;
    btRigidBody* bodies[]={&s.a,point?&s.b:nullptr,fixed?&s.c:nullptr};
    for(auto* body:bodies) if(body) {
        body->setActivationState(DISABLE_DEACTIVATION);
        w.addRigidBody(body,1,0);
    }
    Parameters cfg;
    CHECK(Parameters::defaults(session,cfg)==D6_OK);
    cfg.useForceLimits(true);
    CHECK(cfg.setDrive(Drive::X,{0,128,servo?512.f:8.f,0,1})==D6_OK);
    CHECK(cfg.setTarget(identityPose(),{(servo?.125f:8.f)*q.sign,0,0},{0,0,0})==D6_OK);
    for(int j=0;j<3;++j) {
        const int k=q.reverse?2-j:j;
        if(k==0) CHECK(s.joint.createReferenced(session,w,601,nullptr,&s.a,cfg,backend)==D6_OK);
        if(k==1&&point) {
            s.point.enableFeedback(true);
            s.point.setJointFeedback(&s.reaction);
            CHECK(addBulletPGS(w,s.point,true)==D6_OK);
        }
        if(k==2&&fixed) CHECK(addPhysXTGS(w,s.fixed,true)==D6_OK);
    }
    auto* probe_owner=s.joint.coordinate();
    CHECK(probe_owner && &probe_owner->getRigidBodyB()==&s.a &&
          &s.point.getRigidBodyA()==&s.a && &s.fixed.getRigidBodyA()==&s.a);
    CHECK(w.getConstraintBackend(probe_owner)==(tgs?BT_CONSTRAINT_BACKEND_PHYSX_TGS:BT_CONSTRAINT_BACKEND_BULLET));
    CHECK(!point || w.getConstraintBackend(&s.point)==BT_CONSTRAINT_BACKEND_BULLET);
    CHECK(!fixed || w.getConstraintBackend(&s.fixed)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
    CHECK(w.getNumConstraints()==1+point+fixed);
    int completed=0;
    for(int frame=1;frame<=(q.failure?3:2);++frame) {
        probe_frame=frame;
        const bool fail=q.failure&&frame==2;
        if(arm) arm(nullptr,fail?1:0,fail?1:0);
        Observe watch(probe_owner,point?&s.point:nullptr,fixed?&s.fixed:nullptr);
        double x[3]={},v[3]={},force[3]={1.,point?-2.:0.,fixed?-5.:0.};
        if(servo) {force[1]=point && std::abs(q.load)==1?4.*q.load:0;
                   force[2]=fixed && std::abs(q.load)==2?2.*q.load:0;}
        for(int k=0;k<3;++k) if(auto* b=bodies[k]) {
            x[k]=b->getCenterOfMassPosition().x();v[k]=b->getLinearVelocity().x();
            if(!fail) b->applyCentralForce(btVector3(btScalar(force[k]),0,0));
        }
        const int result=observe && emit?btStepWithSolverHooks(w,watch,dt,1,dt):w.stepSimulation(dt,1,dt);
        CHECK(s.ticks.ok && !s.dispatcher.getNumManifolds());
        CHECK(w.integrations==int(!fixed && !fail));
        w.integrations=0;
        if(counter && emit) {
            calls<<probe_case<<','<<frame<<','<<counter()<<','<<result<<','<<int(w.lastStatus())<<'\n';
            CHECK(counter()==1);
        }
        JointInfo ji; CacheInfo ci;
        CHECK(s.joint.info(ji)==D6_OK && s.joint.cacheInfo(ci)==D6_OK);
        D6CacheV1 snapshot={},cache={};
        const int snap=s.joint.lastImpulseSnapshot(snapshot);
        const int reuse=s.joint.lastImpulseCache(cache);
        if(fail) {
            CHECK(result==-1&&w.lastStatus()==D6_SOURCE_REJECTED);
            CHECK(!ji.feedbackValid && !ji.hasLastBatch && snap==D6_NO_SAMPLE && reuse==D6_NO_SAMPLE);
            CHECK(!ci.seeded && !ci.captured);
            if(observe && emit)CHECK(watch.stream.empty() && !watch.ok && watch.completions==1 && watch.lastSteps==-1);
            CHECK(s.ticks.starts==completed && s.ticks.stops==completed);
            for(int k=0;k<3;++k) if(auto* b=bodies[k]) {
                closeTo(b->getCenterOfMassPosition().x(),x[k]);closeTo(b->getLinearVelocity().x(),v[k]);
            }
            continue;
        }
        ++completed;
        CHECK(result==1 && w.getTgsStatus().isOk() && w.lastStatus()==D6_OK);
        CHECK(s.ticks.starts==completed && s.ticks.stops==completed);
        CHECK(ji.feedbackValid && ji.hasLastBatch && ji.backend==backend);
        D6PolicyPlanV1 plan={};
        CHECK(s.joint.lastPlan(plan)==D6_OK && plan.source.count==1 && plan.active.count==1);
        CHECK(plan.origin[0]==0 && plan.source.rows[0].kind==D6_ROW_DRIVE && plan.source.rows[0].axis==0);
        btPhysXTgsJointRows raw;
        CHECK(s.joint.lastRows(raw)==D6_OK && raw.m_rows.size()==1 && raw.m_owner==probe_owner);
        const int sj=w.getBulletPreparedJointRowCount(),tj=w.getTgsPreparedRowCount(),over=w.getInterleavedIterationCount();
        CHECK(!w.getBulletPreparedContactRowCount() && !w.getContactRouting().getPreparedManifoldCount());
        CHECK(sj==(fixed?3*int(point)+int(!tgs):0) && tj==6*int(fixed)+int(tgs));
        CHECK(over==(point&&fixed?it:0));
        const auto& fx=s.fixed.getPhysXTgsFeedback();
        const double j=ji.forceB.x()*dt,jb=point?s.reaction.m_appliedForceBodyB.x()*dt:0,jc=fixed?fx.m_forceB.x()*dt:0;
        if(!servo) closeTo(j,q.sign*8*dt);
        closeTo(ji.forceA.x()*dt,-j);
        CHECK(!tgs || snap==D6_NO_SAMPLE);
        CHECK((reuse==D6_OK)==(q.mode!=0&&!fixed));
        CHECK((snap==D6_OK)==!tgs);
        if(snap==D6_OK) closeTo(snapshot.velocity[0],-j);
        CHECK(ci.seeded==unsigned(q.mode==2 && !fixed && frame==2));
        if(frame==3) CHECK(!ci.seeded && !ci.maxSeed);
        if(emit) frames<<probe_case<<','<<q.route<<','<<q.mode<<','<<q.p<<','<<q.v<<','<<q.sign<<','<<q.reverse
              <<','<<q.native<<','<<q.load<<','<<frame<<','<<sj<<','<<tj<<','<<over
              <<','<<j<<','<<jb<<','<<jc<<','<<int(snap==D6_OK)<<','<<int(reuse==D6_OK)
              <<','<<ci.captured<<','<<ci.seeded<<','<<ci.maxSeed<<','<<plan.origin[0]
              <<','<<(fixed?fx.m_residual.positionIterationResidual:0)
              <<','<<(fixed?fx.m_residual.velocityIterationResidual:0);
        Result& r=data.at(completed-1);
        r.value[0]=j;r.value[1]=jb;r.value[2]=jc;
        r.velRes=fixed?fx.m_residual.velocityIterationResidual:0;
        for(int k=0;k<3;++k) {
            auto* b=bodies[k];
            const double x1=b?b->getCenterOfMassPosition().x():0,v1=b?b->getLinearVelocity().x():0;
            const double impulse=k==0?j-jb-jc:k==1?jb:jc;
            closeTo(v1-v[k],force[k]*dt+impulse);
            if(!fixed) closeTo(x1-x[k],dt*v1);
            r.value[3+k]=x1;r.value[6+k]=v1;
            if(emit) frames<<','<<x[k]<<','<<v[k]<<','<<force[k]<<','<<x1<<','<<v1;
        }
        if(emit) frames<<'\n';
        if(observe && emit)watch.check(q,r,ci.maxSeed,x,v,force);
    }
    CHECK(completed==2);
    CHECK(s.joint.destroy()==D6_OK);
    return data;
}
void execute(const Session& session,const std::string& suite) {
    Capabilities c;
    CHECK(capabilities(session,c)==D6_OK && c.ordinaryPgsWarmStart && !c.tgsRowSeeds &&
          !c.twoPhaseRestart && !c.storedImpulseDelta);
    for(const char* label:{"1","2","3A","3B"}) {
        const std::string r=label;
        if(suite=="failure") {
            auto retry=run(session,{r,2,2,1,1,0,0,0,true});
            auto cold=run(session,{r,1,2,1,1,0,0,0,false},false);
            for(int i:{0,1})for(unsigned field=0;field<9;field++)closeTo(retry[i].value[field],cold[i].value[field]);
            continue;
        }
        for(int n=0;n<=(r!="1");++n) {
            Trajectory drives[2],loads[2][2],pass[2][2][2];
            for(int mode:{0,1,2}) for(int order:{0,1}) for(int sign:{1,-1}) {
                auto t=run(session,{r,mode,2,1,sign,order,n,0,false});
                if(mode==2 && !order)drives[sign<0]=t;
                if(mode!=0)pass[mode-1][order][sign<0]=t;
            }
            if(r!="1") {
                auto a=run(session,{r,2,2,0,1,0,n,0,false});
                for(int k=3;k<=5;k++)closeTo(a[0].value[k],drives[0][0].value[k]);
                CHECK(a[0].velRes==0 && drives[0][0].velRes>0);
                CHECK(std::abs(a[0].value[8]-drives[0][0].value[8])>1e-6);
                run(session,{r,2,4,1,1,0,n,0,false});
            } else for(int sign:{1,-1}) {
                double shift[2]={};
                for(int order:{0,1})shift[order]=sign*(pass[1][order][sign<0][1].value[7]-pass[0][order][sign<0][1].value[7]);
                closeTo(std::min(shift[0],shift[1]),0);closeTo(std::max(shift[0],shift[1]),1./32);
            }
            for(int load:{-1,1,-2,2}) {
                if((r=="1"&&std::abs(load)==2)||(r=="2"&&std::abs(load)==1)) continue;
                loads[std::abs(load)-1][load<0]=run(session,{r,2,4,1,1,0,n,load,false});
            }
            for(int k:{1,2}) {
                if((r=="1"&&k==2)||(r=="2"&&k==1))continue;
                CHECK(std::max(std::abs(drives[0][0].value[k]-drives[1][0].value[k]),
                               std::abs(drives[0][1].value[k]-drives[1][1].value[k]))>1e-5);
                CHECK(std::abs(loads[k-1][0][0].value[0]-loads[k-1][1][0].value[0])>1e-5);
            }
        }
    }
    CHECK(probe_case==(suite=="failure"?4:118));
}
}
int main(int argc,char** argv) {
    try {
        if(argc==2 && std::string(argv[1])=="builtin"){builtinControl();return 0;}
        CHECK(argc==4 || argc==5);
        const std::string folder=argv[2],suite=argv[3];
        CHECK(suite=="all" || (suite=="failure" && argc==5));
        observe=std::getenv("BT_OBSERVE") && std::strcmp(std::getenv("BT_OBSERVE"),"1")==0;
        frames.open(folder+"/frames.csv");calls.open(folder+"/provider.csv");events.open(folder+"/events.csv");
        CHECK(frames&&calls&&events);
        events<<std::setprecision(17)<<"case,frame,group,stage,backend,phase,iteration,mixed,native,owner,row,source,impulse,min,max,v0,v1\n";
        calls<<"case,frame,calls,result,status\n";
        frames<<std::setprecision(17)<<"case,route,mode,p,v,sign,reverse,native,load,frame,si,tg,over,J,JB,JC,snapshot,cache,captured,seeded,maxseed,origin,posRes,velRes";
        for(char k='A';k<='C';++k) frames<<",x0"<<k<<",v0"<<k<<",F"<<k<<",x1"<<k<<",v1"<<k;
        frames<<'\n';
        void* real=nullptr;void* shim=nullptr;
        if(argc==5) {
            real=dlopen(argv[1],RTLD_NOW|RTLD_LOCAL);
            shim=dlopen(argv[4],RTLD_NOW|RTLD_LOCAL);
            CHECK(real&&shim);
            auto query=reinterpret_cast<D6QueryFn>(dlsym(real,D6PREP_ENTRY));
            auto policy=reinterpret_cast<D6PolicyQueryFn>(dlsym(real,D6_POLICY_ENTRY));
            auto bind=reinterpret_cast<void (*)(D6PolicyQueryFn)>(dlsym(shim,"probe_bind_policy"));
            arm=reinterpret_cast<Arm>(dlsym(shim,"d6test_arm"));
            counter=reinterpret_cast<unsigned(*)()>(dlsym(shim,"d6test_calls"));
            D6PrepApiV1 api={};
            CHECK(query&&policy&&bind&&arm&&counter && query(D6PREP_ABI_V1,sizeof(api),&api)==D6_OK);
            bind(policy);arm(&api,0,0);
        }
        Module module; Session session;
        CHECK(module.open(argc==5?argv[4]:argv[1])==D6_OK && module.acquireAdvanced(session)==D6_OK);
        execute(session,suite);
        session.reset();CHECK(module.close()==D6_OK);
        if(shim) CHECK(dlclose(shim)==0 && dlclose(real)==0);
        for(auto* f:{&frames,&calls,&events}) {f->flush();CHECK(*f);}
        std::cout<<"PASS suite="<<suite<<" cases="<<probe_case<<" observe="<<observe<<" bytes="<<sizeof(btScalar)<<" provider="<<(shim?"counter":"original")<<'\n';
    } catch(const std::exception& e) {
        std::cerr<<"case "<<probe_case<<" frame "<<probe_frame<<" "<<e.what()<<'\n';
        return 1;
    }
}
