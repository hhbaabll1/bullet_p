// Observe the real SI and TGS pools. Reconstruct the motion from the loads
// and the three independently sampled X impulses, never from a D6 trace.
#include <d6i/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <algorithm>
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
D6THostV2 phases{};
H session=0;
FILE* csv=nullptr;
constexpr double dt=1./128;
constexpr int P=4,Vt=2,N=3;
int path,Vs,sign,reverseOrder,removePoint,stride;
unsigned worlds=0,steps=0,scans=0,overlap=0,restarts=0;
const btVector3 X(1,0,0),zero(0,0,0),unit(1,1,1);
void nearAt(double a,double b,int line){
    if(!(std::abs(a-b)<4e-6))
        throw std::runtime_error("line "+std::to_string(line)+" "+std::to_string(a)+" != "+std::to_string(b));
}
#define NEAR(a,b) nearAt((a),(b),__LINE__)
struct Frame {
    double x[3]{},v[3]{},load[3]{},endX[3]{},endV[3]{},point=0,fixed=0;
    int paired=0,ns=0,nt=0;
};
struct Capture {
    btRigidBody* body[3];
    btJointFeedback* feedback;
    btPhysXFixedConstraint* fixed;
    std::vector<Frame> frames;
    static Capture& get(btDynamicsWorld* w){return *static_cast<Capture*>(w->getWorldUserInfo());}
    static void pre(btDynamicsWorld* w,btScalar h){
        auto& self=get(w);
        self.frames.emplace_back();
        auto& f=self.frames.back();
        const int forces[]={1,-2,-5};
        CHECK(h==dt);
        for(int i=0;i<3;++i){
            auto& b=*self.body[i];
            f.x[i]=b.getCenterOfMassPosition().x();
            f.v[i]=b.getLinearVelocity().x();
            f.load[i]=sign*forces[i];
            b.applyCentralForce(X*btScalar(f.load[i]));
            NEAR(b.getTotalForce().x(),f.load[i]);
        }
    }
    static void post(btDynamicsWorld* w,btScalar){
        auto& self=get(w);
        auto& f=self.frames.back();
        for(int i=0;i<3;++i){
            auto& b=*self.body[i];
            f.endX[i]=b.getCenterOfMassPosition().x();
            f.endV[i]=b.getLinearVelocity().x();
            CHECK(b.getAngularVelocity().length2()<1e-10 && b.getLinearVelocity().cross(X).length2()<1e-10);
        }
        f.point=removePoint?0:dt*self.feedback->m_appliedForceBodyB.x();
        f.fixed=dt*self.fixed->getPhysXTgsFeedback().m_forceB.x();
        auto& sim=*static_cast<d6x::World*>(w);
        f.paired=sim.getInterleavedIterationCount();
        f.ns=sim.getBulletPreparedJointRowCount();
        f.nt=sim.getTgsPreparedRowCount();
    }
};
struct Observation {
    btSolverEvent event;
    // k=0: D6 world-A, 1: native P2P A-B, 2: migrated Fixed A-C.
    double lambda[3]{},a[3]{},follower[3]{};
};
struct Watch:btSolverHooks {
    btTypedConstraint *owner=nullptr,*native=nullptr,*fixed=nullptr;
    std::vector<Observation> samples;
    btSolverRowKey identify(const btTypedConstraint& x,int i)override{
        return {&x==owner?1u:&x==native?2u:&x==fixed?3u:4u,unsigned(i+1)};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& rows)override{
        if(e.dt!=dt || !e.interleaved || (e.backend!=BT_HOOK_SI && e.backend!=BT_HOOK_TGS))return false;
        Observation r{};r.event=e;
        unsigned mask=0;
        for(int j=0;j<rows.size();++j){
            btSolverRowSample s;
            if(!rows.read(j,s) || s.key.owner<1 || s.key.owner>3)return false;
            int i=int(s.key.owner)-1;
            if(s.source<0 || s.source>=(i==0?1:i==1?3:6) || s.key.row!=unsigned(s.source+1))return false;
            const unsigned row=1u<<((i==0?0:i==1?1:4)+s.source);
            if((mask&row) || !std::isfinite(s.impulse) || s.impulse<s.lower || s.impulse>s.upper)return false;
            mask|=row;
            if(s.source){if(btFabs(s.impulse)>1e-6)return false;continue;}
            if(i==0 && (s.lower!=-8*dt || s.upper!=8*dt))return false;
            r.lambda[i]=s.impulse;
            r.a[i]=s.velocity[i?0:1].x();
            r.follower[i]=s.velocity[1].x();
        }
        if(mask!=(e.backend==BT_HOOK_TGS?1008u:removePoint?1u:15u))return false;
        samples.push_back(r);return true;
    }
};
struct Call {
    H w;
    D6Status rc=D6_OK;
    static int invoke(void* opaque){
        auto& c=*static_cast<Call*>(opaque);
        D6XStepV2 s{D6X_ABI_V2,sizeof s,unsigned(stride),0,dt};
        D6TOptionsV2 o{D6T_ABI_V2,sizeof o,P,unsigned(Vs),
            unsigned(D6T_NATIVE)|unsigned(D6T_INTERLEAVED)|(path==2?unsigned(D6T_RESTART):0u),0};
        c.rc=path?phases.step(c.w,&o,sizeof o,&s,sizeof s):host.step(c.w,&s,sizeof s);
        return c.rc==D6_OK?stride:-1;
    }
};
double verify(const Watch& watch,size_t& at,const Frame& f,int frame,unsigned sub){
    const int ns=P+Vs,nt=P+Vt;
    CHECK(f.ns==(removePoint?1:4) && f.nt==6 && f.paired==std::min(ns,nt));
    double base[3],x[3],v[3],lambda[3]{};
    for(int i=0;i<3;++i){base[i]=v[i]=f.v[i]+dt*f.load[i];x[i]=f.x[i];}
    auto update=[&](){
        v[0]=base[0]-lambda[0]+lambda[1]+lambda[2];
        v[1]=base[1]-lambda[1];v[2]=base[2]-lambda[2];
    };
    unsigned groups[3]{};
    auto read=[&](int backend,int kind,int it,int phase)->const Observation&{
        CHECK(at<watch.samples.size());
        const auto& r=watch.samples[at++];
        const auto& e=r.event;
        CHECK(e.backend==backend && e.kind==kind && e.substep==sub);
        if(kind==BT_HOOK_PREPARED)groups[backend]=e.group;
        else CHECK(groups[backend]==e.group);
        if(kind!=BT_HOOK_PREPARED && kind!=BT_HOOK_WRITEBACK)CHECK(it==e.iteration && e.phase==phase);
        const bool si=backend==BT_HOOK_SI;
        if(kind==BT_HOOK_AFTER){
            if(si){lambda[0]=r.lambda[0];lambda[1]=r.lambda[1];}
            else lambda[2]=r.lambda[2];
            update();
        }
        for(int i=si?0:2;i<(si?(removePoint?1:2):3);++i){
            NEAR(r.lambda[i],lambda[i]);
            if(kind==BT_HOOK_BEFORE || kind==BT_HOOK_AFTER || kind==BT_HOOK_PHASE){
                NEAR(r.a[i],v[0]);if(i)NEAR(r.follower[i],v[i]);
            }
        }
        return r;
    };
    read(BT_HOOK_SI,BT_HOOK_PREPARED,-1,0);read(BT_HOOK_TGS,BT_HOOK_PREPARED,-1,0);
    for(int it=0;it<std::max(ns,nt);++it){
        const int phase=it<P?BT_HOOK_POSITION:BT_HOOK_VELOCITY;
        if(it==P && path==2){
            // The SI motor alone restarts. Recompute the expected boundary
            // from retained native and TGS totals and the once-applied load.
            NEAR(lambda[0],-sign*8*dt);
            if(!frame){CHECK(std::abs(lambda[2])>1e-6);if(!removePoint)CHECK(std::abs(lambda[1])>1e-6);}
            lambda[0]=0;update();++restarts;
        }
        for(int backend:{BT_HOOK_SI,BT_HOOK_TGS}){
            if(it>=(backend==BT_HOOK_SI?ns:nt))continue;
            if(!it || it==P)read(backend,BT_HOOK_PHASE,it,phase);
            const double before=v[0];
            read(backend,BT_HOOK_BEFORE,it,phase);
            read(backend,BT_HOOK_AFTER,it,phase);
            NEAR(v[0]+v[1]+v[2],base[0]+base[1]+base[2]-lambda[0]);
            if(backend==BT_HOOK_TGS && it<P)
                for(int i=0;i<3;++i)x[i]+=v[i]*(dt/P);
            std::fprintf(csv,"%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                worlds,path,Vs,sign,reverseOrder,removePoint,stride,frame,backend,it,phase,before,v[0],v[1],v[2],
                lambda[0],lambda[1],lambda[2],x[0],x[1],x[2]);
            ++scans;
        }
    }
    read(BT_HOOK_TGS,BT_HOOK_WRITEBACK,0,0);read(BT_HOOK_SI,BT_HOOK_WRITEBACK,0,0);
    for(int i=0;i<3;++i){NEAR(f.endX[i],x[i]);NEAR(f.endV[i],v[i]);}
    NEAR(f.point,-lambda[1]);NEAR(f.fixed,-lambda[2]);NEAR(lambda[0],-sign*8*dt);
    if(!frame){
        CHECK(std::abs(f.fixed)>1e-6);
        if(removePoint)NEAR(f.endV[1],base[1]);else CHECK(std::abs(f.point)>1e-6);
    }
    ++steps;overlap+=unsigned(f.paired);
    return -lambda[0];
}
std::vector<double> run(){
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    btRigidBody a(1,nullptr,&shape,unit),b(1,nullptr,&shape,unit),c(1,nullptr,&shape,unit);
    btJointFeedback fb{};
    btPoint2PointConstraint point(a,b,zero,zero);
    point.enableFeedback(true);point.setJointFeedback(&fb);
    const auto id=btTransform::getIdentity();
    btPhysXFixedConstraint fixed(a,c,id,id);
    Capture capture{{&a,&b,&c},&fb,&fixed,{}};
    d6x::World sim(&dispatcher,&broad,&cfg);
    H w=0,ha=0,j=0;
    OK(sim.bind(w));sim.setGravity(zero);sim.setTgsIterations(P,Vt);sim.setTgsNativeFloatArithmetic(false);
    auto& si=sim.getSolverInfo();
    si.m_solverMode=0;si.m_splitImpulse=false;si.m_numIterations=P+Vs;si.m_leastSquaresResidualThreshold=-1;
    for(auto* body:{&a,&b,&c}){
        body->setFlags(0);body->setActivationState(DISABLE_DEACTIVATION);sim.addRigidBody(body,1,0);
    }
    OK(sim.track(a,ha));
    D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
    D6XJointV2 d{};
    d.version=D6X_ABI_V2;d.size=sizeof d;d.id=601;d.backend=D6X_PGS;d.bodies[1]=ha;
    d.frame_space[0]=D6X_FRAME_WORLD;d.frame_space[1]=D6X_FRAME_COM;
    d.actor_in_com[0]=d.actor_in_com[1]=d6::identityPose();
    d.desc=input.desc;d.desc.limits_are_forces=1;d.desc.preprocessing=D6_PRE_LEGACY;
    d.desc.axis[0].drive={0,128,8,0,1};d.desc.axis[0].target_velocity=8*sign;
    btTypedConstraint* owner=nullptr;
    for(int i=0;i<3;++i)switch(reverseOrder?2-i:i){
        case 0:OK(k.create(session,w,&d,sizeof d,0,&j));owner=sim.getConstraint(sim.getNumConstraints()-1);break;
        case 1:OK(d6::addBulletPGS(sim,point,true));break;
        case 2:OK(d6::addPhysXTGS(sim,fixed,true));break;
    }
    if(removePoint)sim.removeConstraint(&point);
    CHECK(owner && sim.getConstraintBackend(owner)==BT_CONSTRAINT_BACKEND_BULLET);
    CHECK(sim.getConstraintBackend(&fixed)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
    if(!removePoint)CHECK(sim.getConstraintBackend(&point)==BT_CONSTRAINT_BACKEND_BULLET);
    sim.setInternalTickCallback(Capture::pre,&capture,true);sim.setInternalTickCallback(Capture::post,&capture,false);
    std::vector<double> values;
    for(int frame=0;frame<N;frame+=stride){
        Watch watch;watch.owner=owner;watch.native=&point;watch.fixed=&fixed;
        Call call{w};
        const int completed=btRunWithSolverHooks(sim,watch,Call::invoke,&call);
        OK(call.rc);CHECK(completed==stride && int(capture.frames.size())==frame+stride);
        CHECK(si.m_numIterations==P+Vs && si.m_solverMode==0 && sim.getTgsStatus().isOk());
        size_t at=0;double motor=0;
        for(int i=0;i<stride;++i){
            auto& f=capture.frames[frame+i];
            motor=verify(watch,at,f,frame+i,unsigned(i+1));
            for(int b=0;b<3;++b){values.push_back(f.endX[b]);values.push_back(f.endV[b]);}
            values.push_back(f.point);values.push_back(f.fixed);
        }
        CHECK(at==watch.samples.size());
        D6XJointInfoV2 st{};OK(host.info(w,j,&st,sizeof st));
        CHECK(st.feedback_valid && st.completed==unsigned(frame+stride) && st.prepare_calls==st.completed);
        NEAR(st.force[1][0]*dt,motor);
    }
    sim.removeConstraint(&fixed);if(!removePoint)sim.removeConstraint(&point);
    OK(host.destroy(w,j));OK(sim.untrack(ha));
    for(auto* body:{&a,&b,&c})sim.removeRigidBody(body);
    OK(sim.unbind());++worlds;
    return values;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"world,path,si_velocity,sign,reverse,removed,stride,substep,backend,iteration,phase,before_a,after_a,after_b,after_c,d6,p2p,fixed,x_a,x_b,x_c\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    for(path=0;path<3;++path)for(int budget:{1,2,4}){
        Vs=budget;
        for(reverseOrder=0;reverseOrder<2;++reverseOrder)for(removePoint=0;removePoint<2;++removePoint){
            std::vector<double> forward;
            for(int direction:{1,-1}){
                sign=direction;stride=1;const auto singles=run();stride=N;const auto batch=run();
                CHECK(singles.size()==24 && batch==singles);
                if(direction==1)forward=singles;
                else for(size_t i=0;i<singles.size();++i)NEAR(-singles[i],forward[i]);
            }
        }
    }
    CHECK(worlds==144 && steps==432 && scans==5328 && overlap==2448 && restarts==144);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(csv) && !std::fclose(csv));
    std::printf("EXCHANGE PASS worlds=%u substeps=%u sweeps=%u overlap=%u restarts=%u\n",worlds,steps,scans,overlap,restarts);return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"exchange world=%u path=%d Vs=%d sign=%d reverse=%d removed=%d stride=%d steps=%u scans=%u %s\n",
        worlds,path,Vs,sign,reverseOrder,removePoint,stride,steps,scans,e.what());return 1;
}
