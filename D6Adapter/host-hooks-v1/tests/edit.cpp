// Controlled edits in an actual external joint. All quantities use powers of two.
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <cmath>
#include <iostream>
#include <cstdlib>
#include <limits>
#include <stdexcept>
using namespace d6;
#define CHECK(x) do{if(!(x)){std::cerr<<"FAIL "<<__LINE__<<" "<<#x<<std::endl;std::exit(1);}}while(0)
static const btScalar dt=btScalar(1)/128, initial=-btScalar(1)/32, finalJ=-btScalar(1)/64;
static const btVector3 z(0,0,0),unit(1,1,1);
static void nearValue(btScalar x,btScalar expected){
    if(!(std::abs(x-expected)<2e-6)){std::cerr<<"actual="<<x<<" expected="<<expected<<std::endl;std::exit(2);}
}
enum Fault { Clean, BadSeed, Repeat, Late, BadKernel, KernelThrow, Veto, Duplicate, InvalidID, MaxFault };
struct Probe:btSolverHooks {
    const btTypedConstraint* drive;
    const btTypedConstraint* point;
    bool tgs,first=true,accepted=false,fired=false;
    int scale,prepared=0,kernels=0,commits=0,completions=0,steps=0;
    Fault fault;
    int aliases=0;
    Probe(const btTypedConstraint* d,const btTypedConstraint* p,bool isTgs,int mult,Fault f)
        :drive(d),point(p),tgs(isTgs),scale(mult),fault(f){}
    btSolverRowKey identify(const btTypedConstraint& c,int src) override{
        if(fault==InvalidID && &c==drive){fired=true;return btSolverRowKey(601,0);}
        if(fault==Duplicate && &c!=drive){if(++aliases==2)fired=true;return btSolverRowKey(&c==point?602:603,1);}
        return btSolverRowKey(&c==drive?601:&c==point?602:603,&c==drive?0xabc:src+1);
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b) override{
        for(int i=0;i<b.size();++i){
            btSolverRowSample r; CHECK(b.read(i,r));
            bool target=r.key.owner==601;
            if(first && e.kind==BT_HOOK_BEFORE){
                CHECK(e.iteration==0);
                nearValue(r.velocity[target?1:0].x(),-initial*scale);
                first=false;
            }
            if(!target)continue;
            CHECK(r.key.row==0xabc && e.backend==(tgs?BT_HOOK_TGS:BT_HOOK_SI));
            if(e.kind==BT_HOOK_PREPARED){
                ++prepared;nearValue(r.impulse,0);
                if(fault==BadSeed){fired=true;CHECK(!b.seed(i,10));continue;}
                CHECK(b.seed(i,initial));
                if(fault==Repeat){fired=true;CHECK(!b.seed(i,initial));}
                CHECK(b.select(i));
            }
            if(e.kind==BT_HOOK_BEFORE && !kernels){
                nearValue(r.impulse,initial);
                if(fault==Late){fired=true;CHECK(!b.seed(i,initial));}
            }
            if(e.kind==BT_HOOK_WRITEBACK){
                CHECK(kernels>0);nearValue(r.impulse,finalJ);
                if(fault==Veto){fired=true;return false;}
                ++commits;
            }
        }
        return true;
    }
    bool solve(const btSolverEvent&,const btSolverRowSample& r,btScalar& next) override{
        CHECK(r.key.owner==601);
        nearValue(r.impulse,kernels?finalJ:initial);
        if(fault==BadKernel){fired=true;next=std::numeric_limits<btScalar>::quiet_NaN();return true;}
        if(fault==KernelThrow){fired=true;throw std::runtime_error("kernel");}
        ++kernels;next=finalJ;return true;
    }
    void complete(bool ok,int n) override{++completions;accepted=ok;steps=n;}
};
static void run(const Session& session,int route,int native,int cpu,int scale,Fault f){
    std::cout<<"route="<<route<<" native="<<native<<" cpu="<<cpu<<" scale="<<scale<<" fault="<<int(f)<<std::endl;
    bool point=route!=2,fixed=route!=1,tgs=route==2||route==32;
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg); btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    btRigidBody a(1,nullptr,&shape,unit),b(1,nullptr,&shape,unit),c(1,nullptr,&shape,unit);
    btPoint2PointConstraint p(a,b,z,z);
    btPhysXFixedConstraint x(a,c,btTransform::getIdentity(),btTransform::getIdentity());
    World w(&dispatcher,&broad,&cfg);
    w.setGravity(z); w.setTgsIterations(2,1); w.setTgsNativeFloatArithmetic(native);
    if(cpu){btPhysXCpuSceneSettings o;o.m_enabled=true;CHECK(w.getContactRouting().setCpuSceneSettings(o).isOk());}
    w.getSolverInfo().m_numIterations=fixed?3:1;
    w.getSolverInfo().m_solverMode&=~(SOLVER_USE_WARMSTARTING|SOLVER_RANDMIZE_ORDER);
    for(auto* body:{&a,point?&b:nullptr,fixed?&c:nullptr}) if(body){
        w.addRigidBody(body,1,0);body->setActivationState(DISABLE_DEACTIVATION);
    }
    Parameters pars; Joint joint;
    CHECK(Parameters::defaults(session,pars)==D6_OK);pars.useForceLimits(true);
    CHECK(pars.setMassScale({1,1,float(scale),1})==D6_OK);
    CHECK(pars.setDrive(Drive::X,{0,128,8,0,1})==D6_OK);
    CHECK(pars.setTarget(identityPose(),{8,0,0},{0,0,0})==D6_OK);
    CHECK(joint.createReferenced(session,w,601,nullptr,&a,pars,tgs?Backend::TGS:Backend::PGS)==D6_OK);
    if(point)CHECK(addBulletPGS(w,p,true)==D6_OK);
    if(fixed)CHECK(addPhysXTGS(w,x,true)==D6_OK);
    if(f!=Clean){
        Probe broken(joint.coordinate(),&p,tgs,scale,f);
        CHECK(btStepWithSolverHooks(w,broken,dt,1,dt)==-1);
        CHECK(broken.fired && !broken.accepted && broken.completions==1 && broken.steps==-1);
        for(auto* body:{&a,&b,&c}) {
            CHECK(body->getCompanionId()==-1);
            CHECK(body->getLinearVelocity()==z && body->getAngularVelocity()==z && body->getCenterOfMassPosition()==z);
        }
    }
    Probe ok(joint.coordinate(),&p,tgs,scale,Clean);
    CHECK(btStepWithSolverHooks(w,ok,dt,1,dt)==1);
    CHECK(ok.completions==1 && ok.steps==1 && ok.accepted && ok.prepared==1 && ok.commits==1 && ok.kernels && !ok.first);
    JointInfo ji;CHECK(joint.info(ji)==D6_OK);nearValue(ji.forceB.x(),-finalJ/dt);
    nearValue((a.getLinearVelocity()+b.getLinearVelocity()+c.getLinearVelocity()).x(),-finalJ*scale);
    CHECK(joint.destroy()==D6_OK);
    while(w.getNumConstraints()) w.removeConstraint(w.getConstraint(0));
    for(auto* body:{&a,&b,&c})if(body->isInWorld())w.removeRigidBody(body);
}
int main(int argc,char** argv){
    CHECK(argc==2);Module module;Session session;
    CHECK(module.open(argv[1])==D6_OK && module.acquireAdvanced(session)==D6_OK);
    int count=0,fails=0;
    for(int route:{1,2,31,32})for(int n=0;n<=(route!=1);++n)for(int cpu=0;cpu<=(route!=1);++cpu)
        for(int mult:{1,2})for(int f=0;f<MaxFault;++f){
            run(session,route,n,cpu,mult,Fault(f));++count;fails+=f!=0;
        }
    session.reset();CHECK(module.close()==D6_OK);
    std::cout<<"PASS edits="<<count<<" rejected_and_retried="<<fails<<" bytes="<<sizeof(btScalar)<<std::endl;
}
