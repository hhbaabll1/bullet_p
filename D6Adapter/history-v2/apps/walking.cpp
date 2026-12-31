// 14 physical hinge pairs and a single sole on a plane. This minimal
// fixture exercises the source application's actual solver types. Its
// parameters and geometry deliberately do not stand in for the HD1910 MJCF.
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include "WalkingPhaseSolver.h"
#include "WalkingBulletContactSolver.h"
#include "Hd1910Servo.h"
#include "BulletCollision/CollisionShapes/btEmptyShape.h"
#include "BulletCollision/CollisionShapes/btStaticPlaneShape.h"

namespace {
using namespace microduck;
using namespace physxbridge;
using Kind=WalkingContactSolve;
using Ptr=std::unique_ptr<btTypedConstraint>;
constexpr btScalar dt=.005f;

void bank() {
    const Hd1910Parameters params{.3,2,1,.005,7,.05,.01,.001,.25,1,.01,.01,.01,.01,.01,.01};
    Hd1910ServoBank a(params,14), b(params,14);
    const std::vector<double> zero(14), goal(14,.5);
    auto before=a.compute(zero,zero,zero,zero);
    b.compute(zero,zero,zero,zero);
    need(before[0].motorTorque==0,"Servo zero state");
    auto bad=goal;
    bad.back()=std::numeric_limits<double>::quiet_NaN();
    bool failed=false;
    try {a.compute(zero,zero,bad,zero);} catch(const std::invalid_argument&) {failed=true;}
    need(failed,"Nonfinite bank sample accepted");
    for(unsigned k=0;k<=kHd1910Lag+8;++k){
        auto x=a.compute(zero,zero,goal,zero);
        auto y=b.compute(zero,zero,goal,zero);
        for(std::size_t i=0;i<14;++i){
            need(x[i].delayedTarget==(k<kHd1910Lag?0.:.5),"Servo command delay");
            need(x[i].motorTorque==y[i].motorTorque && x[i].frictionBudget==y[i].frictionBudget,
                 "Partially committed servo bank");
            need(x[i].frictionBudget>0 && std::abs(x[i].motorTorque)<=params.forceLimit(),"Servo limits");
        }
    }
    a.reset();
    need(a.compute(zero,zero,goal,zero)[0].delayedTarget==.5,"Servo reset");
    std::puts("servo synthetic=1 channels=14 lag=4 rollback=1 reset=1");
}

struct Fixture {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    btEmptyShape empty;
    btSphereShape sole{.05f};
    btStaticPlaneShape plane{btVector3(0,0,1),0};
    btRigidBody ground{0,nullptr,&plane};
    TwoPhaseContext context;
    std::vector<WalkingPhaseAudit> phases;
    ContactObservation observation;
    walkingmixed::RecoveryContactLaw law;
    std::unique_ptr<btConstraintSolver> solver;
    std::vector<std::unique_ptr<btRigidBody>> bodies;
    std::vector<Ptr> joints;
    std::unique_ptr<btDiscreteDynamicsWorld> world;
    ~Fixture(){
        if(!world)return;
        for(auto& j:joints)world->removeConstraint(j.get());
        for(auto& b:bodies)world->removeRigidBody(b.get());
        if(ground.getBroadphaseHandle())world->removeRigidBody(&ground);
    }
    void build(bool d6,bool correct,bool loaded,bool mjcf,Kind mode,int condim){
        if(d6){
            configureContext(context);
            context.allowPgsContacts=true;
            context.restartPgsVelocityFromZero=true;
            law.certifiedVelocities=&context.certifiedVelocities;
            law.material=[condim](const btManifoldPoint&,const btRigidBody*,const btRigidBody*){
                walkingmixed::RecoveryContactMaterial m;
                m.mu=.6;m.inverseWeight=1.;m.condim=condim;
                return m;
            };
            using D6=TwoPhaseSolver<WalkingPhaseSolver<TwoPhasePGSBase>>;
            auto* s=new ContactSolverAudit<D6>(observation,context,phases,correct,observation,mode,
                                               mode==Kind::Recovery?&law:nullptr);
            s->enableJointResiduals();
            solver.reset(s);
            world.reset(new TwoPhaseWorld(context,&dispatcher,&broad,s,&cfg));
        }else{
            if(mjcf){
                using MLCP=WalkingPhaseSolver<WalkingBulletContactSolver>;
                auto* s=new ContactSolverAudit<MLCP>(observation,phases,correct,observation);
                s->configure(observation,nullptr);s->enableJointResiduals();solver.reset(s);
            }else{
                using SI=WalkingPhaseSolver<btSequentialImpulseConstraintSolver>;
                auto* s=new ContactSolverAudit<SI>(observation,phases,correct,observation);
                s->enableJointResiduals();solver.reset(s);
            }
            world.reset(new btDiscreteDynamicsWorld(&dispatcher,&broad,solver.get(),&cfg));
        }
        configureWorld(*world);
        world->getSolverInfo().m_globalCfm=world->getSolverInfo().m_frictionCFM=0;
        world->getSolverInfo().m_solverMode |= SOLVER_USE_2_FRICTION_DIRECTIONS |
                                             SOLVER_DISABLE_VELOCITY_DEPENDENT_FRICTION_DIRECTION;
        if(loaded){
            world->setGravity(btVector3(0,0,-9.81f));
            ground.setUserIndex(-1);ground.setFriction(1);
            world->addRigidBody(&ground,2,1);
        }
        const auto I=btTransform::getIdentity();
        for(int i=0;i<=14;++i){
            btCollisionShape* shape=&empty;
            if(i==1 && loaded)shape=&sole;
            auto* b=new btRigidBody(1,nullptr,shape,btVector3(.2,.2,.2));
            bodies.emplace_back(b);
            b->setActivationState(DISABLE_DEACTIVATION);b->setFlags(0);
            b->setUserIndex(i); b->setFriction(.6f);
            b->setCenterOfMassTransform(btTransform(btQuaternion::getIdentity(),btVector3(0,0,.0499f)));
            if(loaded)b->setLinearVelocity(btVector3(.01f,0,-.02f));
            b->setAngularVelocity(btVector3(0,0,i*.001f));
            world->addRigidBody(b,1,i==1?2:0);
            if(!i)continue;
            auto& root=*bodies.front();
            WalkingServoRowInputs input{i*.001f,.005f,.002f,.01f,.25f};
            if(d6){
                auto* hinge=new WalkingD6Hinge(context,root,*b,makeD6Limit(I,I,-.55f,.55f,true));
                hinge->servoRows=input;joints.emplace_back(hinge);
            }else{
                auto* hinge=new WalkingNativeHinge(root,*b,I,I,true);
                hinge->setLimit(-.55f,.55f,1,.3f,1);
                hinge->servoRows=input;joints.emplace_back(hinge);
            }
            world->addConstraint(joints.back().get(),true);
        }
        bodies.back()->applyCentralForce(btVector3(1,0,0));
    }
};
void probe(bool d6,bool correct,bool loaded,bool mjcf,Kind mode,int condim=0){
    Fixture f;f.build(d6,correct,loaded,mjcf,mode,condim);
    need(f.world->stepSimulation(dt,0,dt)==1,"Expected one physical step");
    const auto& a=f.observation;
    const unsigned count=d6?2:1;
    need(f.phases.size()==count && a.hingeRows==(d6?126:98),"Wrong solver group or servo row count");
    if(d6){
        need(f.context.positionPhases==1 && f.context.velocityPhases==1 &&
             f.context.completedFeedbackSubsteps==1,"Two-phase bypassed");
        for(auto& j:f.joints){
            auto* h=dynamic_cast<WalkingD6Hinge*>(j.get());
            need(h && h->builds==1 && h->finished==7 && h->servoFinalized==2 && h->servoFinished==2,
                 "D6 limit and servo row accounting");
        }
    }
    need(a.normalRows==int(loaded) && a.tangentRows==2*int(loaded),"Contact row ownership");
    if(loaded)need(a.normalImpulse>0 && a.mixedPhaseStarts==int(count),"Unloaded contact or phase missing");
    const bool mixed=loaded && mode!=Kind::Pgs;
    for(const auto& p:f.phases){
        need(std::isfinite(p.finalResidual) && !p.mixedWarnedWriteback,"Uncertified finite writeback");
        if(mixed || mjcf)need(!p.sweeps,"Direct contact unexpectedly ran ordinary PGS");
        else need(p.sweeps>0,"Missing PGS iterations");
        if((correct && !loaded)||mixed)
            need(p.blockBoundedRows>=14 && p.blockFreeRows>0,"Missing block projection");
        else need(!p.blockBoundedRows && !p.blockFreeRows,"Unexpected contact projection");
        if(mode==Kind::Recovery)
            need(p.recoveryGroundRows==1 && p.recoverySelfRows==0 &&
                 p.recoveryNormalOnlyRows==unsigned(condim==1) &&
                 p.recoveryFrictionPoints==unsigned(condim==3),"Wrong recovery law");
    }
    auto& last=f.phases.back();
    std::printf("walking synthetic=1 backend=%s correction=%s loaded=%d law=%s condim=%d phases=%u "
                "hinge_rows=%d normals=%d tangents=%d sweeps=%u free=%d bounded=%d normal_J=%.9g "
                "mixed_residual=%.9g final_residual=%.9g\n",
                d6?"d6":"bullet",correct?"block":"pgs",int(loaded),
                mjcf?"mjcf-dantzig":walkingContactSolveName(mode),condim,count,a.hingeRows,
                a.normalRows,a.tangentRows,last.sweeps,last.blockFreeRows,last.blockBoundedRows,
                a.normalImpulse,last.mixedResidual,last.finalResidual);
    std::fflush(stdout);
}
}
int main()try{
    bank();
    for(bool d6:{false,true}){
        for(bool correct:{false,true})probe(d6,correct,false,false,Kind::Pgs);
        probe(d6,false,true,false,Kind::Pgs);
    }
    probe(false,true,true,true,Kind::Pgs);
    probe(true,true,true,false,Kind::Reference);
    probe(true,true,true,false,Kind::Recovery,1);
    probe(true,true,true,false,Kind::Recovery,3);
    std::puts("WALKING PROBE PASS precontact=4 contact=6 synthetic=1");
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"WALKING PROBE FAILED: %s\n",e.what());return 1;}
