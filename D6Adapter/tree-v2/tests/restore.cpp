#include "tree_fixture.hpp"
#include <thread>
#include <limits>
namespace {
struct Gate {
    d6x::TreeWorld* w;
    static bool rejectSecond(void* ptr,uint32_t i){
        auto& g=*static_cast<Gate*>(ptr);
        CHECK(g.w->save()==D6_BUSY && g.w->step(dt)==D6_BUSY);
        return i==0;
    }
    static bool refuse(void*,uint32_t){return false;}
};

void fault(){
    Scene f;auto& w=f.w;
    f.add(f.tree,2,0);
    auto* view=w.getArticulationView(f.tree);
    H j=0;OK(w.create(9,{f.tree,1},{},f.lockX(),tgs,j));
    OK(w.capacity(j,2));OK(w.thresholds(j,5,BT_LARGE_FLOAT));
    CHECK(f.tree.setRuntimeSettings(btPhysXRuntimeSettings()).isOk());
    OK(w.sleep(j));OK(w.protect(true));
    view->addLinkForce(0,16*X);
    OK(w.save());
    // Invalidate the actual TGS input after capture, before tree preparation.
    // The base world can still return one attempted step in this case.
    w.setInternalTickCallback([](btDynamicsWorld* base,btScalar){
        auto& f=*static_cast<Scene*>(base->getWorldUserInfo());
        f.w.getArticulationView(f.tree)->addLinkForce(0,btVector3(std::numeric_limits<btScalar>::quiet_NaN(),0,0));
    },&f,true);
    CHECK(w.step(dt)==D6_HOST_REJECTED);
    w.setInternalTickCallback(nullptr,nullptr,true);
    near(view->getLinkForce(0).x(),16);
    CHECK(f.tree.isSleeping());
    CHECK(w.step(dt,1,Gate::refuse)==D6_HOST_REJECTED);
    JointInfo out;OK(w.info(j,out));
    CHECK(out.completed==0 && !out.broken && w.getConstraintLifecycle().getBreakEvents().size()==0);
    near(view->getLinkForce(0).x(),16);
    OK(w.step(dt));OK(w.info(j,out));
    CHECK(out.completed==1 && out.broken && !f.tree.isSleeping());
    CHECK(w.getConstraintLifecycle().getBreakEvents().size()==1);
    OK(w.restore());OK(w.info(j,out));
    CHECK(out.completed==0 && !out.broken && f.tree.isSleeping());
    CHECK(w.getConstraintLifecycle().getBreakEvents().size()==0);
    OK(w.step(dt));OK(w.info(j,out));CHECK(out.broken && out.completed==1);
    OK(w.protect(false));OK(w.repair(j));OK(w.save());
    CHECK(w.setArticulationLinkMassProperties(f.tree,1,4,one,I,true).isOk());
    CHECK(w.restore()==D6X_STALE);
    CHECK(w.setLinkCollisionShape(f.tree,1,&f.sphere).isOk());
    CHECK(w.protect(true)==D6_UNSUPPORTED && w.save()==D6_UNSUPPORTED);
    OK(w.destroy(j));CHECK(w.removeArticulation(f.tree).isOk());
    std::puts("TREE FAULT PASS host_rejected=1 sleep_restore=1 break_replay=1 guards=2");
}
void verify(bool rigid){
    Scene f;auto& w=f.w;
    f.add(f.tree,2,0);
    // Equal momenta here assume no friction on the incoming joint effort.
    btPhysXArticulationJointParameters jp;jp.m_frictionCoefficient=0;
    CHECK(f.tree.setJointParameters(1,jp,false).isOk());
    ArticulationEndpoint a(f.tree,1),b;
    if(rigid){w.addRigidBody(&f.body,1,0);b=Endpoint(&f.body);}
    else {f.add(f.other,2,0);CHECK(f.other.setJointParameters(1,jp,false).isOk());b={f.other,1};}
    H j=0;
    auto p=f.lockX();
    OK(w.create(7,a,b,p,tgs,j));
    OK(w.capacity(j,3));
    CHECK(w.restore()==D6_NO_SAMPLE);
    CHECK(w.step(0)==D6_INVALID && w.step(dt,0)==D6_INVALID);
    CHECK(w.step(dt,1,Gate::refuse)==D6_UNSUPPORTED);
    D6Status foreign=D6_OK;
    std::thread other([&]{foreign=w.save();});other.join();CHECK(foreign==D6_BUSY);
    OK(w.step(dt,4));
    auto* view=w.getArticulationView(f.tree);CHECK(view);
    auto* proxy=w.getArticulationJointEndpoint(f.tree,1);
    auto version=f.tree.getDefinitionVersion();
    view->addLinkForce(0,X*8);
    view->addJointTorqueMultiDof(0,0,8);
    if(rigid)f.body.applyCentralForce(X*8);
    else w.getArticulationView(f.other)->addLinkForce(0,X*8);
    const btScalar velocity=6*dt;
    OK(w.save());OK(w.protect(true));
    CHECK(w.step(dt,1,Gate::refuse)==D6_HOST_REJECTED);
    near(view->getLinkForce(0).x(),8);near(view->getJointTorqueMultiDof(0)[0],8);
    near(f.tree.getState().m_jointVelocity[0],0);
    if(rigid)near(f.body.getTotalForce().x(),8);
    std::vector<ImpulseSample> h;
    OK(w.history(j,h));CHECK(h.size()==3 && h.front().sequence==2 && h.back().sequence==4);
    Gate gate{&w};
    CHECK(w.step(dt,2,Gate::rejectSecond,&gate)==D6_HOST_REJECTED);
    JointInfo out;
    OK(w.info(j,out));CHECK(out.completed==5 && out.feedbackValid);
    OK(w.history(j,h));CHECK(h.front().sequence==3 && h.back().sequence==5);
    near(f.tree.getState().m_jointVelocity[0],velocity);near(h.back().linearImpulseA.x(),-4*dt);
    near(rigid?f.body.getLinearVelocity().x():f.other.getState().m_jointVelocity[0],velocity);
    auto pose=f.tree.getState().m_jointPosition[0];
    d6x::TreeStats counts;
    OK(w.stats(counts));CHECK(counts.committed==5 && counts.rejected==2 && counts.rolledBack==2 && !counts.poisoned);
    OK(w.step(dt,8));OK(w.restore());
    CHECK(f.tree.getDefinitionVersion()==version && proxy==w.getArticulationJointEndpoint(f.tree,1));
    near(f.tree.getState().m_jointVelocity[0],0);near(view->getJointTorqueMultiDof(0)[0],8);
    OK(w.history(j,h));CHECK(h.back().sequence==4);
    OK(w.step(dt));near(f.tree.getState().m_jointPosition[0],pose);
    near(f.tree.getState().m_jointVelocity[0],velocity);
    OK(w.history(j,h));near(h.back().linearImpulseA.x(),-4*dt);
    OK(w.protect(false));OK(w.restore());
    OK(w.capacity(j,4));CHECK(w.restore()==D6X_STALE);
    OK(w.capacity(j,3));OK(w.save());
    OK(w.destroy(j));OK(w.create(7,a,b,p,tgs,j));
    CHECK(w.restore()==D6X_STALE);
    OK(w.destroy(j));CHECK(w.removeArticulation(f.tree).isOk());
    if(rigid)w.removeRigidBody(&f.body);else CHECK(w.removeArticulation(f.other).isOk());
    std::fprintf(csv,"%s,%.12g,%.12g,%llu,%llu,%llu\n",rigid?"rigid":"cross",double(velocity),
        double(pose),(unsigned long long)counts.committed,(unsigned long long)counts.rejected,
        (unsigned long long)counts.rolledBack);
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3 && d6x::TreeWorld::version()==D6A_ABI_V2);
    csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"endpoint,velocity,position,accepted,rejected,rolled_back\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    verify(false);verify(true);fault();
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(csv) && !std::fclose(csv));
    std::puts("TREE RESTORE PASS scenes=2 rejected=4 restored=4");
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"restore %s\n",e.what());return 1;}
