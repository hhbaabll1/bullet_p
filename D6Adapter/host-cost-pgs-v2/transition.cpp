// Exercise binding / retirement and the hook lifetime in the very same world.
#include "world_fixture.hpp"
#include <BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h>
#include <BulletDynamics/ConstraintSolver/btBackendPreparation.h>
#include <array>
#include <iostream>
static std::array<unsigned,4> hits{};
extern "C" void d6hc_trace(unsigned lane){hits.at(lane)++;}
struct Observe final:btSolverHooks {
    int events=0,completeCalls=0;
    bool allow=true;
    btSolverRowKey identify(const btTypedConstraint&,int n) override{return btSolverRowKey(42,n+1);}
    bool batch(const btSolverEvent&,const btSolverBatch&) override{++events;return allow;}
    void complete(bool ok,int) override { CHECK(ok==allow); ++completeCalls; }
};
// An unregistered third-party derived type with the same constraint tag.
struct Custom final:btPhysXD6Constraint,btBackendPreparation {
    int calls=0;
    using btPhysXD6Constraint::btPhysXD6Constraint;
    btPrepared1D* prepared1D(int) override{++calls;return nullptr;}
};
static void predict(btDynamicsWorld*,btScalar){}
int main(int argc,char** argv)try{
    CHECK(argc==2);
    H plugin=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&plugin));OK(api.acquire(plugin,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    {
        Case f;
        auto& w=f.sim;
        auto& a=f.body;
        const btTransform I=btTransform::getIdentity();
        btPhysXD6Constraint native(f.floor,a,I,I);
        Custom custom(f.floor,a,I,I);
        btPhysXD6Parameters desc;
        for(auto& ax:desc.m_motion)ax=BT_CONSTRAINT_FREE;
        desc.m_motion[BT_CONSTRAINT_Y]=BT_CONSTRAINT_LOCKED;
        CHECK(native.setParameters(desc).isOk() && custom.setParameters(desc).isOk());
        w.addRigidBody(&f.floor,1,0);
        auto add=[&](btTypedConstraint* c){
            w.addConstraint(c,true);
            CHECK(w.setConstraintBackend(c,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
        };
        add(&native);
        const btScalar dt=btScalar(1./128);
        std::puts("case,steps,tgs_rows,si_rows,x,y,vx,vy");
        auto tick=[&](const char* tag,int lane,Observe* obs=nullptr,int n=1){
            hits.fill(0);
            a.applyCentralForce(btVector3(1,2,0));
            const int done=obs?btStepWithSolverHooks(w,*obs,dt*n,n,dt):w.stepSimulation(dt*n,n,dt);
            if(obs && !obs->allow)CHECK(done<0);
            else CHECK(done==n && w.getTgsStatus().isOk());
#ifdef HC_TRACE
            if(lane>=0){
                CHECK(hits[lane]>0);
                CHECK(!hits[lane^1]);
            }
#else
            (void)lane;
#endif
            std::printf("%s,%d,%d,%d,%.17g,%.17g,%.17g,%.17g\n",tag,done,
                w.getTgsPreparedRowCount(),w.getBulletPreparedJointRowCount(),
                double(a.getWorldTransform().getOrigin().x()),double(a.getWorldTransform().getOrigin().y()),
                double(a.getLinearVelocity().x()),double(a.getLinearVelocity().y()));
        };
        tick("bound",0,nullptr,3);
        Observe ob;
        tick("observe",1,&ob);
        CHECK(ob.events>0 && ob.completeCalls==1);
        ob.allow=false;
        tick("reject",1,&ob);
        CHECK(ob.completeCalls==2);
        tick("retry",0);
        w.setInternalTickCallback(predict,nullptr,true);tick("pre",1);
        w.setInternalTickCallback(nullptr,nullptr,true);
        add(&custom);tick("derived",1);CHECK(custom.calls>0);
        w.removeConstraint(&custom);tick("derived-retired",0);
        f.create();tick("advanced-pgs-no-listener",1);
        OK(r.read(f.w,f.j,&f.t,sizeof f.t));CHECK(f.t.count==1 && f.t.rows[0].calls>0);
        OK(h.reroute(f.w,f.j,D6X_TGS));tick("advanced-tgs",1);
        CHECK(w.getTgsPreparedRowCount()==2);
        OK(h.control(f.w,f.j,D6X_DISABLE));tick("disabled",-1);
        OK(h.control(f.w,f.j,D6X_ENABLE));tick("re-enabled",1);
        OK(h.reroute(f.w,f.j,D6X_PGS));tick("switch-back",1);
        OK(h.destroy(f.w,f.j));tick("retired",0);
        CHECK(w.setConstraintBackend(&native,BT_CONSTRAINT_BACKEND_BULLET).isOk());
        tick("si",2);
        ob.allow=true;tick("si-observe",3,&ob);
        tick("si-retired",2);
        w.removeConstraint(&native);
        OK(w.untrack(f.a));w.removeRigidBody(&a);w.removeRigidBody(&f.floor);OK(w.unbind());
    }
    OK(api.release(session));OK(api.close(plugin));OK(api.can_unload());
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
