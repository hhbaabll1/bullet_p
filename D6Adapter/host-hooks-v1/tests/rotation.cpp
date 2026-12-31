// Host-only check for a quaternion lock row, including phase-local dispatch.
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h>
#include <cstdio>
#include <cstdlib>

namespace {
#define VERIFY(expr) do { if(!(expr)){std::fprintf(stderr,"rotation.cpp:%d %s\n",__LINE__,#expr);std::abort();} }while(0)
const btScalar dt=btScalar(1)/128, initial=btScalar(1)/4,
               positionJ=-btScalar(1)/8, velocityJ=btScalar(1)/16;
const btVector3 zero(0,0,0), halfX(btScalar(.5),0,0);
void closeTo(const btVector3& v,const btVector3& expected){
    VERIFY((v-expected).length()<btScalar(2e-6));
}
// Identity frames yield J_A = +X/2 and J_B = -X/2 for the first
// quaternion component. With Ix = 4 and 1 the inverse diagonal is 16/5.
void checkSpin(const btVector3& a,const btVector3& b,btScalar total){
    closeTo(a,halfX*(total/4));
    closeTo(b,-halfX*total);
}
struct Probe:btSolverHooks {
    const btTypedConstraint& fixed;
    const bool tgs,native,release;
    int prep=0,phases=0,before=0,after=0,custom=0,finish=0,done=0;
    btScalar expected=0;
    Probe(const btTypedConstraint& c,bool t,bool n,bool drop)
        :fixed(c),tgs(t),native(n),release(drop){}
    btSolverRowKey identify(const btTypedConstraint& c,int source) override {
        VERIFY(&c==&fixed && source>=0 && source<6);
        return source==3 ? btSolverRowKey(90,4) : btSolverRowKey();
    }
    void verify(const btSolverRowSample& r) const {
        VERIFY(r.source==3 && r.key.owner==90 && r.key.row==4);
        for(int i=0;i<2;i++)closeTo(r.linear[i],zero);
        closeTo(r.angular[0],halfX);closeTo(r.angular[1],-halfX);
        VERIFY(btFabs(r.diagonal-btScalar(16)/5)<btScalar(2e-6));
        VERIFY(btFabs(r.impulse-expected)<btScalar(2e-6));
        checkSpin(r.spin[0],r.spin[1],expected);
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b) override {
        VERIFY(e.backend==(tgs?BT_HOOK_TGS:BT_HOOK_SI) && e.nativeFloat==native);
        btSolverRowSample r;
        VERIFY(b.size()==1 && b.read(0,r));
        if(e.kind==BT_HOOK_AFTER && release && e.phase==BT_HOOK_VELOCITY)
            expected=0; // An unbiased native equality cancels relative spin.
        verify(r);
        switch(e.kind){
            case BT_HOOK_PREPARED:
                ++prep;VERIFY(b.seed(0,initial));expected=initial;break;
            case BT_HOOK_PHASE:
                VERIFY(e.phase==(tgs?(phases?BT_HOOK_VELOCITY:BT_HOOK_POSITION):BT_HOOK_SINGLE));
                VERIFY(b.select(0,!(release && e.phase==BT_HOOK_VELOCITY)));
                ++phases;break;
            case BT_HOOK_BEFORE:
                if(!before)VERIFY(e.iteration==0 && expected==initial);
                ++before;break;
            case BT_HOOK_AFTER:++after;break;
            case BT_HOOK_WRITEBACK:++finish;break;
            default:VERIFY(false);
        }
        return true;
    }
    bool solve(const btSolverEvent& e,const btSolverRowSample& r,btScalar& total) override {
        VERIFY(e.kind==BT_HOOK_BEFORE && !(release && e.phase==BT_HOOK_VELOCITY));
        verify(r);
        total=expected=(e.phase==BT_HOOK_POSITION?positionJ:velocityJ);
        ++custom;return true;
    }
    void complete(bool ok,int steps) override {VERIFY(ok && steps==1);++done;}
};

void run(bool tgs,bool native,bool release){
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btPhysXTgsDynamicsWorld w(&dispatcher,&broad,&cfg);
    btSphereShape shape(btScalar(.125));
    btRigidBody a(1,nullptr,&shape,btVector3(4,2,3)),b(1,nullptr,&shape,btVector3(1,1,1));
    btPhysXFixedConstraint fixed(a,b,btTransform::getIdentity(),btTransform::getIdentity());
    w.setDefaultConstraintBackend(tgs?BT_CONSTRAINT_BACKEND_PHYSX_TGS:BT_CONSTRAINT_BACKEND_BULLET);
    w.setGravity(zero);w.setTgsIterations(2,1);w.setTgsNativeFloatArithmetic(native);
    auto& info=w.getSolverInfo();
    info.m_solverMode=0;info.m_numIterations=3;info.m_leastSquaresResidualThreshold=-1;
    w.addRigidBody(&a,1,0);w.addRigidBody(&b,1,0);w.addConstraint(&fixed);
    Probe p(fixed,tgs,native,release);
    VERIFY(btStepWithSolverHooks(w,p,dt,1,dt)==1);
    VERIFY(p.prep==1 && p.phases==(tgs?2:1) && p.finish==1 && p.done==1);
    VERIFY(p.before==p.after && p.custom>0 && (release?p.custom<p.before:p.custom==p.before));
    checkSpin(a.getAngularVelocity(),b.getAngularVelocity(),release?0:velocityJ);
    closeTo(a.getLinearVelocity(),zero);closeTo(b.getLinearVelocity(),zero);
    w.removeConstraint(&fixed);w.removeRigidBody(&b);w.removeRigidBody(&a);
}
}
int main(){
    run(false,false,false);
    for(int n=0;n<2;++n){run(true,n,false);run(true,n,true);}
    std::printf("PASS angular SI TGS scalar/native phase selection and release bytes=%zu\n",sizeof(btScalar));
    return 0;
}
