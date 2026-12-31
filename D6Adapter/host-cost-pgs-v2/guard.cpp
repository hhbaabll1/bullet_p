// Direct batches exercise SI virtual dispatch, non-default mass and replay.
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <cstdint>
#include <cstring>
using SI=btSequentialImpulseConstraintSolver;
#define CHECK(x) do{ if(!(x)) throw std::runtime_error(#x); }while(0)
int pgsLevel=3;
unsigned long long pgsHits;
void pgsMark(int){}
static int obsolete,virtualCalls,rowCalls;
struct DerivedPoint:btPoint2PointConstraint{
    using btPoint2PointConstraint::btPoint2PointConstraint;
    void solveConstraintObsolete(btSolverBody&,btSolverBody&,btScalar)override{++obsolete;}
};
struct DerivedSolver:SI{
    btScalar solveSingleIteration(int i,btCollisionObject** b,int n,btPersistentManifold** m,int k,
        btTypedConstraint** c,int l,const btContactSolverInfo& info,btIDebugDraw* draw)override{
        ++virtualCalls;
        return SI::solveSingleIteration(i,b,n,m,k,c,l,info,draw);
    }
};
static btSingleConstraintRowSolver original;
static btScalar callback(btSolverBody& a,btSolverBody& b,const btSolverConstraint& c){
    ++rowCalls;
    return original(a,b,c);
}
struct Hash{
    uint64_t v=1469598103934665603ULL;
    template<class T> void add(T x){
        const unsigned char* p=reinterpret_cast<const unsigned char*>(&x);
        for(unsigned i=0;i<sizeof x;++i){v^=p[i];v*=1099511628211ULL;}
    }
    void vec(btVector3 x){for(int j=0;j<3;++j){CHECK(std::isfinite(double(x[j])));add(x[j]);}}
};
enum Test {regular,scaled,budget,early,randomized,disabled,empty,derived,overridden,custom,contact,broken,hinge,limit};
const char* names[]={"regular","scaled","budget","early","random","disabled","zero-row","derived-joint","derived-solver","row-callback","contact","break","hinge"};
void run(Test mode,int k) {
    SI base;DerivedSolver other;
    SI& solver=mode==overridden ? static_cast<SI&>(other):base;
    btSphereShape shape(.25);
    btVector3 z(0,0,0),i(1,2,3);
    btRigidBody root(0,nullptr,&shape,z),a(1,nullptr,&shape,i),b(2,nullptr,&shape,i);
    auto id=btTransform::getIdentity();
    root.setCenterOfMassTransform(id);
    auto t=id;t.setOrigin(btVector3(k*.001,-.03,.04));a.setCenterOfMassTransform(t);
    t.setOrigin(btVector3(.04,.03,k*.003));b.setCenterOfMassTransform(t);
    a.setLinearVelocity(btVector3(.25,k*.01,-.3));
    a.setAngularVelocity(btVector3(.35,-.2,k*.005));
    a.setLinearFactor(btVector3(1,.7,1));b.setAngularFactor(btVector3(.8,1,.6));
    b.setLinearVelocity(btVector3(-.1,-.45,.25));
    btPhysXD6Constraint d(root,a,id,id);
    btPhysXD6Parameters params;
    for(auto& m:params.m_motion)m=BT_CONSTRAINT_FREE;
    if(mode!=empty)params.m_motion[BT_CONSTRAINT_X]=BT_CONSTRAINT_LOCKED;
    CHECK(d.setParameters(params).isOk());
    if(mode==scaled){
        auto c=d.getCommonParameters();
        c.m_inverseMassScale[0]=.5;c.m_inverseMassScale[1]=1.75;
        c.m_inverseInertiaScale[1]=1.25;CHECK(d.setCommonParameters(c).isOk());
    }
    btVector3 pivot(.2,-.1,.05);
    btPoint2PointConstraint point(a,b,pivot,z);DerivedPoint derivedPoint(a,b,pivot,z);
    btHingeConstraint h(a,b,id,id);
    btTypedConstraint* second=&point;
    if(mode==derived)second=&derivedPoint;
    if(mode==hinge)second=&h;
    btJointFeedback f{};
    second->setJointFeedback(&f);second->enableFeedback(true);
    if(mode==budget)second->setOverrideNumSolverIterations(11);
    if(mode==disabled)second->setEnabled(false);
    if(mode==broken)second->setBreakingImpulseThreshold(.0001);
    btCollisionObject* bodies[]={&a,&b};
    btTypedConstraint* joints[]={&d,second};
    if(k%2)std::swap(joints[0],joints[1]);
    btContactSolverInfo info;
    info.m_timeStep=btScalar(1./128);
    info.m_numIterations=6;
    info.m_solverMode=mode==randomized?SOLVER_RANDMIZE_ORDER:0;
    info.m_splitImpulse=mode==contact;
    info.m_leastSquaresResidualThreshold=mode==early?btScalar(1e10):btScalar(-1);
    if(mode==custom){
        original=solver.getScalarConstraintRowSolverGeneric();
        solver.setConstraintRowSolverGeneric(callback);
    }
    btPersistentManifold man(&a,&b,0,.05,.01);
    btManifoldPoint cp(z,z,btVector3(0,1,0),-.02);
    cp.m_combinedFriction=.5;cp.m_positionWorldOnA=a.getCenterOfMassPosition();
    cp.m_positionWorldOnB=b.getCenterOfMassPosition();
    if(mode==contact)man.addManifoldPoint(cp);
    btPersistentManifold* manifold=&man;
    obsolete=virtualCalls=rowCalls=0;pgsHits=0;
    solver.solveGroup(bodies,2,&manifold,mode==contact,joints,2,info,nullptr,nullptr);
    auto& s=solver.m_analyticsData;
    CHECK(s.m_numIterationsUsed==(mode==early?1:mode==budget?11:6));
    CHECK(obsolete==(mode==derived?6:0));
    CHECK(virtualCalls==(mode==overridden?6:0));
    CHECK((rowCalls>0)==(mode==custom));
    CHECK((!second->isEnabled())==(mode==disabled||mode==broken));
    const bool eligible=mode==regular||mode==scaled||mode==early||mode==budget||mode==hinge||mode==broken;
#ifdef DIAG
    CHECK(pgsHits==unsigned(eligible));
#endif
    Hash result;
    for(auto* rb:{&a,&b}){result.vec(rb->getLinearVelocity());result.vec(rb->getAngularVelocity());}
    result.vec(f.m_appliedForceBodyA);result.vec(f.m_appliedTorqueBodyA);
    result.vec(f.m_appliedForceBodyB);result.vec(f.m_appliedTorqueBodyB);
    result.add(s.m_remainingLeastSquaresResidual);result.add(s.m_numSolverCalls);
    result.add(s.m_islandId);result.add(s.m_numBodies);result.add(s.m_numContactManifolds);
    result.add(solver.getRandSeed());result.add(second->isEnabled());
    if(mode==contact)result.add(man.getContactPoint(0).m_appliedImpulse);
    printf("%s,%d,%d,%d,%d,%d,%d,%016llx\n",names[mode],k,int(eligible),s.m_numIterationsUsed,obsolete,virtualCalls,rowCalls,(unsigned long long)result.v);
}
int main(){
    puts("case,seed,compact,iterations,obsolete,virtual,rowCalls,signature");
    for(int j=0;j<limit;++j)for(int k=0;k<32;++k){
        try{run(Test(j),k);} catch(const std::exception& e){fprintf(stderr,"%s seed %d %s\n",names[j],k,e.what());return 1;}
    }
}
