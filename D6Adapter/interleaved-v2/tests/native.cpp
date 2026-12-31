// Reuse the same five real joint constructors as mode one. Equal masses,
// one axis: native A-B and TGS A-C impose v_A=v_B=v_C while the external
// D6 drive delivers (4*sign - v_A) impulse at dt=1/128.
#include <d6i/host.h>
#include <pgs_joints.hpp>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include "world_fixture.hpp"
#include <memory>
namespace {
D6THostV2 phases{};
unsigned worlds=0;
double worst=0;
void near(double x,double y){
    worst=std::max(worst,std::abs(x-y));CHECK(std::abs(x-y)<2e-5);
}
void test(pgs::Case kind,int path,int order,int direction,double load){
    Case f;
    auto& sim=f.sim;
    sim.setTgsIterations(32,32);sim.getSolverInfo().m_numIterations=64;
    const btVector3 one(1,1,1);
    btRigidBody b(1,nullptr,&f.shape,one),c(1,nullptr,&f.shape,one);
    for(auto* x:{&b,&c}){
        x->setFlags(0);x->setActivationState(DISABLE_DEACTIVATION);sim.addRigidBody(x,1,0);
    }
    auto id=btTransform::getIdentity();
    btPhysXFixedConstraint fixed(f.body,c,id,id);
    std::unique_ptr<btTypedConstraint> joint(pgs::makeJoint(kind,f.body,b));
    btJointFeedback fb{};joint->setJointFeedback(&fb);
    f.d.desc.axis[0].motion=D6_FREE;
    f.d.desc.axis[1].drive={0,128,1024,0,1};f.d.desc.axis[1].target_velocity=4*direction;
    for(int i=0;i<3;++i)switch(order?2-i:i){
        case 0:f.create();break;
        case 1:OK(d6::addBulletPGS(sim,*joint,true));break;
        case 2:OK(d6::addPhysXTGS(sim,fixed,true));break;
    }
    b.applyCentralForce(btVector3(0,load/step.dt,0));
    if(path){
        D6TOptionsV2 opt{D6T_ABI_V2,sizeof opt,32,32,unsigned(D6T_NATIVE)|unsigned(D6T_INTERLEAVED),0};
        if(path==2)opt.flags|=D6T_RESTART;
        OK(phases.step(f.w,&opt,sizeof opt,&step,sizeof step));
        D6TTraceV2 tr{};OK(phases.read(f.w,f.j,&tr,sizeof tr));
        CHECK(tr.count==1 && tr.integrated==2);
    }else OK(h.step(f.w,&step,sizeof step));
    CHECK(sim.getInterleavedIterationCount()==64 && sim.getTgsPreparedRowCount()==6);
    D6XJointInfoV2 status{};OK(h.info(f.w,f.j,&status,sizeof status));
    CHECK(status.feedback_valid && status.prepare_calls==1 && status.backend==D6X_PGS);
    const auto drive=status.force[1][1]*step.dt,native=fb.m_appliedForceBodyB.y()*step.dt;
    const auto migrated=fixed.getPhysXTgsFeedback().m_forceB.y()*step.dt;
    const double expected=(4*direction+load)/4;
    const double va=f.body.getLinearVelocity().y(),vb=b.getLinearVelocity().y(),vc=c.getLinearVelocity().y();
    std::fprintf(out,"%s,%d,%d,%d,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g\n",
        pgs::names[kind],path,order,direction,load,drive,native,migrated,va,vb,vc,expected);
    near(va,expected);near(vb,expected);near(vc,expected);
    near(drive,4*direction-va);near(native,vb-load);near(migrated,vc);
    near(va+vb+vc,drive+load);
    sim.removeConstraint(&fixed);sim.removeConstraint(joint.get());
    sim.removeRigidBody(&c);sim.removeRigidBody(&b);f.close();++worlds;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"native,path,reverse,sign,load,drive,bullet,tgs,va,vb,vc,expected\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    for(auto kind:{pgs::Point,pgs::Hinge,pgs::Slider,pgs::Fixed,pgs::Generic})
        for(int path=0;path<3;++path)for(int order:{0,1})for(int sign:{-1,1})
            for(double load:{0.,-.5})test(kind,path,order,sign,load);
    CHECK(worlds==120);OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("CROSS NATIVE PASS worlds=%u worst=%.9g\n",worlds,worst);return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"cross native world=%u worst=%.9g %s\n",worlds,worst,e.what());return 1;
}
