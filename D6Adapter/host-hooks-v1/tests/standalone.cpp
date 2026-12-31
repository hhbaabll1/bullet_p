// Host-only client. No adapter, provider, or private solver headers.
#include <btBulletDynamicsCommon.h>
#include <LinearMath/btMinMax.h>
#include <BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <initializer_list>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <thread>
#include <utility>

namespace {
const btScalar dt=btScalar(1)/128;
const int sweeps=4;
const btVector3 zero(0,0,0), one(1,1,1), pivot(0,btScalar(.25),btScalar(.125));

// A check inside a callback must not be mistaken for an expected veto.
void check(bool ok,const char* expr,int line){
    if(!ok){
        std::fprintf(stderr,"standalone.cpp:%d failed: %s\n",line,expr);
        std::abort();
    }
}
#define EXPECT(expr) check(bool(expr),#expr,__LINE__)

struct Scene {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    btPhysXTgsDynamicsWorld world{&dispatcher,&broad,&cfg};
    btSphereShape shape{btScalar(.125)};
    btRigidBody a{1,nullptr,&shape,one}, b{1,nullptr,&shape,one};
    btRigidBody c{1,nullptr,&shape,one}, d{1,nullptr,&shape,one};
    btPoint2PointConstraint left{a,b,pivot,pivot},right{c,d,pivot,pivot};
    Scene(){
        world.setGravity(zero);
        world.setDefaultConstraintBackend(BT_CONSTRAINT_BACKEND_BULLET);
        auto& info=world.getSolverInfo();
        info.m_solverMode=0;
        info.m_minimumSolverBatchSize=1;
        info.m_numIterations=sweeps;
        info.m_leastSquaresResidualThreshold=-1;
        for(auto* body:{&a,&b,&c,&d}){
            body->setFlags(0);
            body->setActivationState(DISABLE_DEACTIVATION);
            world.addRigidBody(body,1,0);
        }
        a.setLinearVelocity(btVector3(1,2,-1));
        c.setLinearVelocity(btVector3(-1,1,2));
        world.addConstraint(&left);
        world.addConstraint(&right);
    }
    ~Scene(){
        world.removeConstraint(&right);world.removeConstraint(&left);
        for(auto* body:{&a,&b,&c,&d})world.removeRigidBody(body);
    }
    void advance(int count){
        EXPECT(world.stepSimulation(dt*count,count,dt)==count);
    }
    static void compare(const btRigidBody& lhs,const btRigidBody& rhs){
        const btScalar tol=sizeof(btScalar)==4 ? btScalar(3e-5) : btScalar(1e-12);
        EXPECT((lhs.getLinearVelocity()-rhs.getLinearVelocity()).length()<tol);
        EXPECT((lhs.getAngularVelocity()-rhs.getAngularVelocity()).length()<tol);
        EXPECT((lhs.getCenterOfMassPosition()-rhs.getCenterOfMassPosition()).length()<tol);
        for(int i=0;i<3;++i)
            EXPECT((lhs.getWorldTransform().getBasis()[i]-rhs.getWorldTransform().getBasis()[i]).length()<tol);
    }
    void compare(const Scene& ref)const{
        compare(a,ref.a);compare(b,ref.b);compare(c,ref.c);compare(d,ref.d);
    }
};

struct Hook : btSolverHooks {
    Scene& scene;
    bool both=true,custom=true,inject=false,checkedAccess=false;
    int prepared=0,phase=0,before=0,after=0,finish=0,kernels=0,completed=0,reported=-5;
    bool accepted=false;
    std::set<std::pair<unsigned,unsigned>> groups;
    std::set<std::pair<unsigned,uint64_t>> owners;
    btSolverBatch stale;
    explicit Hook(Scene& s):scene(s){}
    btSolverRowKey identify(const btTypedConstraint& owner,int source) override {
        EXPECT(source>=0 && source<3);
        if(&owner==&scene.left)return btSolverRowKey(11,source+1);
        EXPECT(&owner==&scene.right);
        return both?btSolverRowKey(22,source+1):btSolverRowKey();
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b) override {
        EXPECT(e.backend==BT_HOOK_SI && e.phase==BT_HOOK_SINGLE && !e.interleaved && e.dt==dt);
        EXPECT(b.valid() && b.size()==3 && !stale.valid());
        stale=b;
        btSolverRowSample row;
        EXPECT(b.read(0,row));
        const uint64_t id=row.key.owner;
        EXPECT(id==11 || (both && id==22));
        for(int i=0;i<3;++i){
            EXPECT(b.read(i,row) && row.key.owner==id);
            EXPECT(row.key.row==uint64_t(i+1) && row.source==i && row.diagonal>0);
        }
        if(e.kind==BT_HOOK_PREPARED){
            ++prepared;
            EXPECT(groups.emplace(e.substep,e.group).second);
            EXPECT(owners.emplace(e.substep,id).second);
            if(!checkedAccess){
                bool denied=false;
                std::thread other([&](){
                    btSolverRowSample copy;
                    denied=!b.valid() && !b.size() && !b.read(0,copy) && !b.seed(0,0) && !b.select(0);
                });
                other.join();
                EXPECT(denied && b.valid());
                EXPECT(btStepWithSolverHooks(scene.world,*this,dt,1,dt)==-1);
                EXPECT(completed==0);
                checkedAccess=true;
            }
            // Only the left island opts into a replacement. Remaining rows
            // continue through the active host kernel.
            if(custom && id==11)for(int i=0;i<3;++i)EXPECT(b.select(i));
        }else if(e.kind==BT_HOOK_PHASE)++phase;
        else if(e.kind==BT_HOOK_BEFORE)++before;
        else if(e.kind==BT_HOOK_AFTER){
            ++after;
            if(inject)throw 17;
        }else if(e.kind==BT_HOOK_WRITEBACK)++finish;
        else EXPECT(false);
        return true;
    }
    bool solve(const btSolverEvent& e,const btSolverRowSample& r,btScalar& total) override {
        EXPECT(custom && e.kind==BT_HOOK_BEFORE && r.key.owner==11 && !stale.valid());
        ++kernels;
        // Same equation and evaluation order as Bullet's scalar SI row.
        btScalar delta=r.rhs-r.impulse*r.cfm;
        for(int i=0;i<2;++i){
            const btScalar projection=r.linear[i].dot(r.deltaVelocity[i])+r.angular[i].dot(r.deltaSpin[i]);
            delta-=projection*r.diagonal;
        }
        total=btClamped(r.impulse+delta,r.lower,r.upper);
        return true;
    }
    void complete(bool ok,int count) override {
        ++completed;accepted=ok;reported=count;
        btSolverRowSample row;
        EXPECT(!stale.valid() && stale.size()==0 && !stale.read(0,row));
        EXPECT(!stale.select(0) && !stale.seed(0,0));
    }
    void success(int steps,int batches,int replacements) const {
        EXPECT(completed==1 && accepted && reported==steps);
        EXPECT(phase==batches && prepared==batches && finish==batches);
        EXPECT(before==batches*sweeps && after==before && kernels==replacements);
    }
};

void multiAndScoped(){
    Scene test,ref;
    Hook h(test);
    EXPECT(btStepWithSolverHooks(test.world,h,dt*3,3,dt)==3);
    h.success(3,6,3*sweeps*3);
    EXPECT(h.checkedAccess && h.owners.size()==6 && h.groups.size()==6);
    ref.advance(3);test.compare(ref);
    EXPECT(test.b.getLinearVelocity().length()>0 && test.d.getLinearVelocity().length()>0);
    // The next ordinary call has no hook. A fresh observer makes no selection.
    test.advance(1);ref.advance(1);test.compare(ref);
    h.success(3,6,3*sweeps*3);
    Hook observer(test);observer.both=false;observer.custom=false;
    EXPECT(btStepWithSolverHooks(test.world,observer,dt,1,dt)==1);
    observer.success(1,1,0);
    ref.advance(1);test.compare(ref);
}

void inactive(){
    Scene s;
    s.left.setEnabled(false);s.right.setEnabled(false);
    Hook none(s);
    EXPECT(btStepWithSolverHooks(s.world,none,dt,1,dt)==1);
    none.success(1,0,0);
    EXPECT(s.b.getLinearVelocity().isZero() && s.d.getLinearVelocity().isZero());
    s.right.setEnabled(true);
    Hook hidden(s);hidden.both=false;
    EXPECT(btStepWithSolverHooks(s.world,hidden,dt,1,dt)==1);
    hidden.success(1,0,0);
    EXPECT(s.b.getLinearVelocity().isZero() && s.d.getLinearVelocity().length()>0);
}

void retry(){
    Scene s,ref;
    Hook reject(s);reject.inject=true;
    EXPECT(btStepWithSolverHooks(s.world,reject,dt,1,dt)==-1);
    EXPECT(reject.completed==1 && !reject.accepted && reject.reported==-1);
    EXPECT(reject.after==1 && !reject.finish && !s.world.getConstraintLifecycle().busy());
    s.compare(ref);
    for(auto* b:{&s.a,&s.b,&s.c,&s.d})EXPECT(b->getCompanionId()==-1);
    Hook retry(s);
    EXPECT(btStepWithSolverHooks(s.world,retry,dt,1,dt)==1);
    retry.success(1,2,3*sweeps);
    ref.advance(1);s.compare(ref);
}
}

int main(){
    multiAndScoped();inactive();retry();
    std::printf("PASS host-only SI scalar_bytes=%zu multi_substeps=3 islands=2 custom_rows=3 scoped_selection hidden disabled thread token recursion reject_retry\n",
                sizeof(btScalar));
    return 0;
}
