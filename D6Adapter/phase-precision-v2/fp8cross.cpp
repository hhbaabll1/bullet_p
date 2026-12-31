// X11. All three constraints share B. Reconstruct the motion independently
// from J^T*dLambda of each solver and the four known inertias. In particular
// the V boundary cannot be faked by merely clearing a row's accumulated total.
#include <d6h/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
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
D6JHostV2 k{};
D6HHostV2 h{};
D6THostV2 t{};
H session=0;
constexpr double dt=1./128;
constexpr D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,dt};
constexpr int P=3,Vt=2;
int native,restart,Vs,sign,iteration,backend;
unsigned worlds=0,boundaries=0,tiny=0,scans=0;
FILE* out=nullptr;
double worst=0;
void nearValue(double v,double ref,int line,double tol=2e-5){
    const auto error=std::abs(v-ref);
    worst=std::max(worst,error);
    if(!std::isfinite(error) || error>tol){
        std::fprintf(stderr,"actual %.17g expected %.17g tol %.9g\n",v,ref,tol);
        throw std::runtime_error("reconstruction line "+std::to_string(line));
    }
}
#define SAME(v,ref) nearValue((v),(ref),__LINE__)
struct Event {
    btSolverEvent e;
    std::vector<btSolverRowSample> rows;
};
struct Watch final:btSolverHooks {
    const btTypedConstraint *d6=nullptr,*point=nullptr,*fixed=nullptr;
    std::vector<Event> log;
    btSolverRowKey identify(const btTypedConstraint& c,int i)override{
        return {&c==d6?1u:&c==point?2u:&c==fixed?3u:0u,unsigned(i+1)};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b)override{
        if(e.kind!=BT_HOOK_BEFORE && e.kind!=BT_HOOK_AFTER)return true;
        const bool si=e.backend==BT_HOOK_SI;
        if(!e.interleaved || e.dt!=dt || b.size()!=(si?4:6))return false;
        if(!si && (e.backend!=BT_HOOK_TGS || e.nativeFloat!=bool(native)))return false;
        log.push_back({e,{}});
        unsigned seen=0;
        for(int i=0;i<b.size();++i){
            btSolverRowSample r;
            if(!b.read(i,r) || !r.key.owner || r.key.owner>3 || r.source<0 ||
               r.source>=(r.key.owner==1?1:r.key.owner==2?3:6) ||
               r.key.row!=unsigned(r.source+1))return false;
            seen|=1u<<((r.key.owner==1?0:r.key.owner==2?1:4)+r.source);
            log.back().rows.push_back(r);
        }
        return seen==(si?15u:1008u);
    }
};
struct Call {
    H w;
    D6TOptionsV2 o;
    D6Status status=D6_OK;
    static int advance(void* p){
        auto& x=*static_cast<Call*>(p);
        x.status=h.step(x.w,&x.o,sizeof x.o,&tick,sizeof tick);
        return x.status==D6_OK?1:-1;
    }
};
struct Term {double v=0,w=0;};
void run(){
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatch(&config);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    const btVector3 zero(0,0,0),one(1,1,1),arm(0,.25,0);
    const auto identity=btTransform::getIdentity();
    // A and C are SI-only, B and D receive TGS unconstrained preparation.
    btRigidBody a(1,nullptr,&shape,one),b(1,nullptr,&shape,2*one);
    btRigidBody c(1,nullptr,&shape,one),d(1,nullptr,&shape,4*one);
    btRigidBody* body[]={&a,&b,&c,&d};
    const double inertia[]={1,2,1,4};
    const double force[]={sign*0x1p-18,sign*48.,sign*-8.,sign*-16.};
    const double torque[]={sign*-0x1p-19,sign*32.,sign*16.,sign*-64.};
    double pos[]={0,0,sign/128.,0},angle[4]{};
    btPoint2PointConstraint point(b,c,arm,arm);
    btPhysXFixedConstraint fixed(b,d,identity,identity);
    btJointFeedback feedback{};
    point.setJointFeedback(&feedback);
    d6x::World sim(&dispatch,&broad,&config);
    H w=0,ha=0,hb=0,j=0;
    OK(sim.bind(w));sim.setGravity(zero);
    sim.setTgsIterations(P,Vt);sim.setTgsNativeFloatArithmetic(native!=0);
    auto& si=sim.getSolverInfo();
    si.m_numIterations=P+Vs;si.m_erp=.25;si.m_solverMode=0;si.m_splitImpulse=false;
    si.m_leastSquaresResidualThreshold=-1;
    for(int i=0;i<4;++i){
        auto* f=body[i];f->setFlags(0);f->setActivationState(DISABLE_DEACTIVATION);
        auto pose=identity;pose.setOrigin(btVector3(pos[i],0,0));
        f->setCenterOfMassTransform(pose);f->setInterpolationWorldTransform(pose);
        sim.addRigidBody(f,1,0);
    }
    OK(sim.track(a,ha));OK(sim.track(b,hb));
    D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
    D6XJointV2 q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.id=13;q.backend=D6X_PGS;
    q.bodies[0]=ha;q.bodies[1]=hb;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
    q.frame_space[0]=q.frame_space[1]=D6X_FRAME_COM;
    q.desc=input.desc;q.desc.preprocessing=D6_PRE_LEGACY;
    q.desc.axis[0].motion=D6_LOCKED;
    q.desc.frame[0].p.y=q.desc.frame[1].p.y=.5f;
    q.desc.frame[1].p.x=sign*.03125f;
    OK(k.create(session,w,&q,sizeof q,0,sizeof(btScalar)==8?D6J_HOST64:D6J_SOURCE32,&j));
    Watch watch;watch.d6=sim.getConstraint(0);watch.point=&point;watch.fixed=&fixed;
    OK(d6::addBulletPGS(sim,point,true));OK(d6::addPhysXTGS(sim,fixed,true));
    for(int i=0;i<4;++i){
        body[i]->applyCentralForce(btVector3(force[i],0,0));
        body[i]->applyTorque(btVector3(0,0,torque[i]));
    }
    const unsigned flags=unsigned(D6T_NATIVE)|unsigned(D6T_INTERLEAVED)|(restart?unsigned(D6T_RESTART):0u);
    Call call{w,{D6T_ABI_V2,sizeof(D6TOptionsV2),P,unsigned(Vs),flags,0}};
    const int rc=btRunWithSolverHooks(sim,watch,Call::advance,&call);
    OK(call.status);CHECK(rc==1);
    CHECK(sim.getInterleavedIterationCount()==P+std::min(Vs,Vt));
    CHECK(sim.getTgsPreparedRowCount()==6);
    D6TTraceV2 tr{};OK(t.read(w,j,&tr,sizeof tr));
    D6HTraceV2 cuts{};OK(h.read(w,j,&cuts,sizeof cuts));
    for(const auto& body:cuts.body){
        CHECK(body.mask==127 && body.bytes==sizeof(btScalar));
        for(int axis=0;axis<6;++axis)CHECK(body.sample[4][axis]==body.sample[5][axis]);
    }
    CHECK(tr.count==1 && tr.flags==flags);
    // Owner 0 is D6(A,B), 1 is Point(B,C), 2 is Fixed(B,D).
    constexpr int endpoints[3][2]={{0,1},{1,2},{1,3}};
    double lambda[3][6]{};
    Term response[3][4]{};
    auto expected=[&](int i){
        Term x{force[i]*dt,torque[i]*dt/inertia[i]};
        for(auto& part:response){x.v+=part[i].v;x.w+=part[i].w;}
        return x;
    };
    unsigned cursor=0;
    double pFinal=0,nativeBefore=0;
    for(iteration=0;iteration<P+std::max(Vs,Vt);++iteration){
        for(backend=0;backend<2;++backend){
            if(iteration>=P+(backend?Vt:Vs))continue;
            const bool boundary=!backend && iteration==P;
            if(boundary){
                pFinal=lambda[0][0];nativeBefore=lambda[1][0];
                for(auto& part:response){
                    CHECK(std::abs(part[1].v)>1e-4);
                    CHECK(std::abs(part[1].w)>1e-4);
                }
                if(restart){
                    lambda[0][0]=0;
                    for(auto& x:response[0])x=Term{};
                }
                ++boundaries;
            }
            for(int after=0;after<2;++after){
                CHECK(cursor<watch.log.size());
                const auto& ev=watch.log[cursor++];
                CHECK(ev.e.kind==(after?BT_HOOK_AFTER:BT_HOOK_BEFORE));
                CHECK(ev.e.backend==(backend?BT_HOOK_TGS:BT_HOOK_SI));
                CHECK(ev.e.iteration==iteration && ev.e.phase==(iteration<P?BT_HOOK_POSITION:BT_HOOK_VELOCITY));
                // Re-evaluate each response using this sweep's Jacobian. TGS
                // may change its basis across position iterations.
                for(const auto& r:ev.rows){
                    int owner=int(r.key.owner)-1;
                    double& last=lambda[owner][r.source];
                    if(!after){SAME(r.impulse,last);continue;}
                    const double delta=r.impulse-last;last=r.impulse;
                    for(int z=0;z<2;++z){
                        int i=endpoints[owner][z];
                        response[owner][i].v+=double(r.linear[z].x())*delta;
                        response[owner][i].w+=double(r.angular[z].z())*delta/inertia[i];
                    }
                }
                for(const auto& r:ev.rows){
                    int owner=int(r.key.owner)-1;
                    for(int z=0;z<2;++z){
                        int i=endpoints[owner][z];
                        auto x=expected(i);
                        SAME(r.velocity[z].x(),x.v);SAME(r.spin[z].z(),x.w);
                        if(boundary && !after && i<2){
                            const auto& b=cuts.body[i];
                            SAME(b.sample[4][0]+b.sample[0][0]+b.sample[1][0],x.v);
                            SAME(b.sample[4][5]+b.sample[0][5]+b.sample[1][5],x.w);
                            if(restart && i==0)CHECK(b.sample[4][0]==0 && b.sample[4][5]==0);
                            if(restart && i==1)CHECK(b.sample[4][0]!=0 || b.sample[4][5]!=0);
                        }
                        if(boundary && !after && restart && i==0){
                            // In FP32 this load is smaller than one ULP of the
                            // positional correction. Recover it from base state.
                            nearValue(r.velocity[z].x(),force[0]*dt,__LINE__,1e-12);
                            nearValue(r.spin[z].z(),torque[0]*dt,__LINE__,1e-12);
                            ++tiny;
                        }
                    }
                    if(boundary && !after && owner==1 && !r.source){
                        SAME(r.impulse,nativeBefore);
                        // P2P velocity RHS retains external force and torque,
                        // without the initial displacement term.
                        const double speed=dt*(force[1]-force[2]-.25*(torque[1]/2-torque[2]));
                        SAME(r.rhs,-speed*r.diagonal);
                    }
                }
                const auto& first=ev.rows[0];
                const int z=first.key.owner==1?1:0;
                std::fprintf(out,"%d,%d,%d,%d,%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                    native,restart,Vs,sign,iteration,backend,after,lambda[0][0],lambda[1][0],
                    response[0][1].v,response[0][1].w,response[1][1].v,response[1][1].w,
                    response[2][1].v,response[2][1].w,double(first.velocity[z].x()),double(first.spin[z].z()),
                    expected(1).v,expected(1).w);
            }
            ++scans;
        }
        if(iteration<P)for(int i=0;i<4;++i){
            auto x=expected(i);pos[i]+=x.v*dt/P;angle[i]+=x.w*dt/P;
        }
    }
    CHECK(cursor==watch.log.size());
    SAME(tr.rows[0].position_total,pFinal);SAME(tr.rows[0].velocity_initial,restart?0:pFinal);
    SAME(tr.rows[0].velocity_total,lambda[0][0]);
    SAME(feedback.m_appliedForceBodyA.x()*dt,lambda[1][0]);
    SAME(feedback.m_appliedTorqueBodyA.z()*dt,-.25*lambda[1][0]);
    for(int i=0;i<4;++i){
        const auto& f=*body[i];auto x=expected(i);
        SAME(f.getLinearVelocity().x(),x.v);SAME(f.getAngularVelocity().z(),x.w);
        SAME(f.getCenterOfMassPosition().x(),pos[i]);
        const auto rot=f.getCenterOfMassRotation();
        SAME(2*std::atan2(double(rot.z()),double(rot.w())),angle[i]);
    }
    sim.removeConstraint(&fixed);sim.removeConstraint(&point);
    OK(host.destroy(w,j));OK(sim.untrack(ha));OK(sim.untrack(hb));
    for(auto* f:body)sim.removeRigidBody(f);
    OK(sim.unbind());++worlds;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"native,restart,si_velocity,sign,iteration,backend,after,d6,point,d6_v,d6_w,point_v,point_w,tgs_v,tgs_w,v,w,expected_v,expected_w\n");
    H mod=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&mod));OK(api.acquire(mod,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6H_EXT_HOST,D6H_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof t,&t));
    for(native=0;native<=1;++native)for(restart=0;restart<=1;++restart)
        for(int v:{1,2,5})for(int s:{1,-1}){Vs=v;sign=s;run();}
    CHECK(worlds==24 && boundaries==24 && tiny==12 && scans==256);
    OK(api.release(session));OK(api.close(mod));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("FP8 CROSS PASS worlds=%u boundaries=%u tiny=%u sweeps=%u worst=%.9g\n",worlds,boundaries,tiny,scans,worst);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"restart test native=%d restart=%d Vs=%d sign=%d iteration=%d backend=%d %s\n",native,restart,Vs,sign,iteration,backend,e.what());return 1;
}
