// Same one-dimensional loaded triplets for the ABI, built-in and module-free processes.
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h>
#include <BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#ifdef CLIENT
#include <d6x/host.hpp>
#include <d6i/host.h>
#endif
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <stdexcept>
#include <string>
#include <sys/resource.h>

namespace {
#define REQUIRE(x) do{if(!(x))throw std::runtime_error(std::string("line ")+std::to_string(__LINE__)+" " #x);}while(0)
#define OK(x) do{auto code_=(x);if(code_!=D6_OK)throw std::runtime_error(std::string(#x)+" rc="+std::to_string(int(code_)));}while(0)
using H=uint64_t;
using Clock=std::chrono::steady_clock;
constexpr int N=8,Frames=40,Warm=8;
constexpr double dt=1./128;
const btVector3 zero(0,0,0),unit(1,1,1);
const auto identity=btTransform::getIdentity();
enum Policy{Builtin=0,Single=1,Two=2,Restart=3};
#ifdef CLIENT
using World=d6x::World;
D6XApiV2 api{};
D6XHostV2 host{};
D6KHostV2 prepared{};
D6THostV2 phases{};
H module=0,session=0;
#else
using World=btPhysXTgsDynamicsWorld;
#endif
struct Rig{
    btSphereShape shape{.125f};
    btRigidBody anchor{0,nullptr,&shape,zero},a{1,nullptr,&shape,unit},b{1,nullptr,&shape,unit},c{1,nullptr,&shape,unit};
    btPoint2PointConstraint point{a,b,zero,zero};
    btPhysXFixedConstraint fixed{a,c,identity,identity};
    btPhysXD6Constraint d6{anchor,a,identity,identity};
    btJointFeedback pointForce{};
    H first=0,shared=0,j=0;
};
struct Stats{
    uint64_t hash=1469598103934665603ULL;
    double peakX=0,gap=0,peakV=0,point=0,fixed=0,d6=0;
    int si=0,tgs=0,overlap=0;
    void observe(btScalar x){
        REQUIRE(std::isfinite(double(x)));
        const unsigned char* bytes=reinterpret_cast<const unsigned char*>(&x);
        for(unsigned i=0;i<sizeof x;++i){hash^=bytes[i];hash*=1099511628211ULL;}
    }
};
void run(int route,int policy,int sample){
    const bool native=route!=2, migrated=route!=1, tgs=route==2||route==4;
    const bool coupled=route>2;
    REQUIRE(route>=1 && route<=4 && policy>=0 && policy<=3 && !(tgs && policy>1));
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatch(&cfg);
    btDbvtBroadphase broad;
    std::array<Rig,N> rigs;
    World w(&dispatch,&broad,&cfg);
    w.setGravity(zero);
    auto& si=w.getSolverInfo();
    si.m_splitImpulse=false;si.m_solverMode=0;si.m_numIterations=6;si.m_leastSquaresResidualThreshold=-1;
    w.setTgsIterations(4,2);w.setTgsNativeFloatArithmetic(false);
    const auto backend=tgs?BT_CONSTRAINT_BACKEND_PHYSX_TGS:BT_CONSTRAINT_BACKEND_BULLET;
#ifdef CLIENT
    H world=0;
    OK(w.bind(world));
    const D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,dt};
    const D6TOptionsV2 opt{D6T_ABI_V2,sizeof opt,4,2,unsigned(D6T_NATIVE)|
        (coupled?unsigned(D6T_INTERLEAVED):0u)|(policy==Restart?unsigned(D6T_RESTART):0u),0};
#else
    REQUIRE(!policy);
#endif
    int i=0;
    for(auto& r:rigs){
        auto add=[&](btRigidBody& b){
            b.setFlags(0);b.setDamping(0,0);
            b.setCenterOfMassTransform(identity);b.setInterpolationWorldTransform(identity);
            if(b.getInvMass())b.setActivationState(DISABLE_DEACTIVATION);
            w.addRigidBody(&b,1,0);
        };
        add(r.anchor);add(r.a);if(native)add(r.b);if(migrated)add(r.c);
        if(!policy){
            btPhysXD6Parameters d;
            for(auto& m:d.m_motion)m=BT_CONSTRAINT_FREE;
            d.m_motion[BT_CONSTRAINT_X]=BT_CONSTRAINT_LOCKED;d.m_driveLimitsAreForces=true;
            REQUIRE(r.d6.setParameters(d).isOk());
            w.addConstraint(&r.d6,true);
            REQUIRE(w.setConstraintBackend(&r.d6,backend).isOk());
        }
#ifdef CLIENT
        else {
            OK(w.track(r.anchor,r.first));OK(w.track(r.a,r.shared));
            D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
            D6XJointV2 d{};d.version=D6X_ABI_V2;d.size=sizeof d;d.id=i+1;
            d.bodies[0]=r.first;d.bodies[1]=r.shared;
            d.actor_in_com[0]=d.actor_in_com[1]=d6::identityPose();
            d.frame_space[0]=d.frame_space[1]=D6X_FRAME_COM;
            d.backend=tgs?D6X_TGS:D6X_PGS;d.desc=input.desc;
            d.desc.limits_are_forces=1;d.desc.axis[0].motion=D6_LOCKED;
            OK(prepared.create(session,world,&d,sizeof d,0,&r.j));
        }
#endif
        REQUIRE(w.getConstraintBackend(w.getConstraint(w.getNumConstraints()-1))==backend);
        if(native){
            r.point.enableFeedback(true);r.point.setJointFeedback(&r.pointForce);
            w.addConstraint(&r.point,true);
            REQUIRE(w.setConstraintBackend(&r.point,BT_CONSTRAINT_BACKEND_BULLET).isOk());
        }
        if(migrated){
            w.addConstraint(&r.fixed,true);
            REQUIRE(w.setConstraintBackend(&r.fixed,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
        }
        ++i;
    }
    REQUIRE(w.getNumConstraints()==N*(1+int(native)+int(migrated)));
    Stats stats;
    std::array<long long,Frames> ns{};
    for(int frame=0;frame<Frames;++frame){
        const int sign=(frame/8)%2?-1:1;
        const auto start=Clock::now();
        for(auto& r:rigs){
            r.a.applyCentralForce(btVector3(sign,0,0));
            if(native)r.b.applyCentralForce(btVector3(-2*sign,0,0));
            if(migrated)r.c.applyCentralForce(btVector3(-5*sign,0,0));
        }
        int result=0;
#ifdef CLIENT
        if(policy)result=int(policy==Single?host.step(world,&step,sizeof step):phases.step(world,&opt,sizeof opt,&step,sizeof step));
        else
#endif
        result=w.stepSimulation(dt,1,dt)==1?0:-1;
        ns[frame]=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-start).count();
        if(result)throw std::runtime_error("step "+std::to_string(frame)+" code "+std::to_string(result));
        REQUIRE(w.getTgsStatus().isOk() && dispatch.getNumManifolds()==0 && w.getBulletPreparedContactRowCount()==0);
        stats.si=w.getBulletPreparedJointRowCount();
        stats.tgs=w.getTgsPreparedRowCount();
        stats.overlap=w.getInterleavedIterationCount();
        REQUIRE(stats.tgs==N*(6*int(migrated)+int(tgs)));
        if(migrated)REQUIRE(stats.si==N*(3*int(native)+int(!tgs)));
        REQUIRE(stats.overlap==(coupled?6:0));
        for(auto& r:rigs){
            auto read=[&](btRigidBody& b){
                const btVector3 x=b.getCenterOfMassPosition(),v=b.getLinearVelocity();
                REQUIRE(x.cross(btVector3(1,0,0)).length2()<1e-10 && v.cross(btVector3(1,0,0)).length2()<1e-10);
                REQUIRE(b.getAngularVelocity().length2()<1e-10);
                stats.observe(x.x());stats.observe(v.x());
                stats.peakX=std::max(stats.peakX,std::abs(double(x.x())));
                stats.gap=std::max(stats.gap,std::abs(double(x.x()-r.a.getCenterOfMassPosition().x())));
                stats.peakV=std::max(stats.peakV,std::abs(double(v.x())));
            };
            read(r.a);
            stats.gap=std::max(stats.gap,std::abs(double(r.a.getCenterOfMassPosition().x())));
            if(native){
                read(r.b);
                stats.point=std::max(stats.point,std::abs(double(r.pointForce.m_appliedForceBodyB.x()))*dt);
            }
            if(migrated){
                read(r.c);
                stats.fixed=std::max(stats.fixed,std::abs(double(r.fixed.getPhysXTgsFeedback().m_forceB.x()))*dt);
            }
            double force=r.d6.getPhysXTgsFeedback().m_forceB.x();
#ifdef CLIENT
            if(policy){
                D6XJointInfoV2 info{};OK(host.info(world,r.j,&info,sizeof info));
                REQUIRE(info.feedback_valid && info.batch_valid && !info.broken && info.prepare_calls==unsigned(frame+1));
                force=info.force[1][0];
                if(policy>1){
                    D6TTraceV2 tr{};OK(phases.read(world,r.j,&tr,sizeof tr));
                    REQUIRE(tr.count==1 && tr.position_iterations==4 && tr.velocity_iterations==2 && tr.completed==unsigned(frame+1));
                }
            }
#endif
            stats.d6=std::max(stats.d6,std::abs(force)*dt);
        }
    }
    REQUIRE((!native||stats.point>1e-6) && (!migrated||stats.fixed>1e-6) && stats.d6>1e-6);
    for(auto& r:rigs){
        if(native)w.removeConstraint(&r.point);
        if(migrated)w.removeConstraint(&r.fixed);
#ifdef CLIENT
        if(policy){OK(host.destroy(world,r.j));OK(w.untrack(r.shared));OK(w.untrack(r.first));}
        else
#endif
        w.removeConstraint(&r.d6);
        if(migrated)w.removeRigidBody(&r.c);
        if(native)w.removeRigidBody(&r.b);
        w.removeRigidBody(&r.a);w.removeRigidBody(&r.anchor);
    }
#ifdef CLIENT
    OK(w.unbind());
#endif
    rusage usage{};REQUIRE(!getrusage(RUSAGE_SELF,&usage));
    std::printf("%d,%016llx,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d,%d,%d,%ld",
        sample,(unsigned long long)stats.hash,stats.peakX,stats.gap,stats.peakV,stats.point,stats.fixed,stats.d6,
        stats.si,stats.tgs,stats.overlap,usage.ru_maxrss);
    for(int j=Warm;j<Frames;++j)std::printf(",%lld",ns[j]);
    std::puts("");
}
}
int main(int argc,char** argv) try {
    REQUIRE(argc==5);
#ifdef CLIENT
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));REQUIRE(api.host_scalar_bytes==sizeof(btScalar));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof prepared,&prepared));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
#endif
    for(int i=0;i<std::stoi(argv[4]);++i)run(std::stoi(argv[2]),std::stoi(argv[3]),i);
#ifdef CLIENT
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
#endif
    return 0;
} catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return 1;}
