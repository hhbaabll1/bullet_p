// Exercise the original solver at its matrix boundary. None of these
// observers or fault injections are linked into the application worker.
#include "btBulletDynamicsCommon.h"
#include "btPhysXD6DriveConstraint.h"
#include "btPhysXTwoPhase.h"
#include "PhysXPreprocessedPairs.h"
#include "BulletDynamics/MLCPSolvers/btSemismoothNewtonSolver.h"
#include "BulletDynamics/MLCPSolvers/btSolveProjectedGaussSeidel.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

extern bool gUseMatrixMultiply;
namespace {
using namespace physxbridge;
using namespace physx;
using Drive=btPhysXD6DriveConstraint;
using Mode=PreprocessMode;
using Kind=D6DriveRowKind;
constexpr btScalar dt=1.f/128;
std::ofstream csv;
const char* label="startup";
unsigned calls=0, fallbackCases=0, rejections=0, projections=0, pgsRuns=0;
#define REQUIRE(x) do { if(!(x)) throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__)); } while(0)

struct Pair {
    int upper=-1,lower=-1,lock=-1;
    explicit Pair(const D6DriveRows& r) {
        for(int i=0;i<r.count;i++){
            if(r.ids[i].kind==Kind::Upper)upper=i;
            if(r.ids[i].kind==Kind::Lower)lower=i;
            if(r.ids[i].kind==Kind::LinearLock)lock=i;
        }
        REQUIRE(upper>=0 && lower>=0 && upper!=lower);
    }
};

// At the exact source center neither limit retains bias. A nonzero locked
// Y error adds bias to the transformed positional equations only.
void certificate(const Drive& d){
    const auto& src=d.getSourceRows();
    const auto& prep=d.getPreparedRows();
    const auto& t=d.getRowTransform();
    const Pair p(prep);
    REQUIRE(src.count==3 && p.lock>=0);
    const int u=t.sourceIndex[p.upper],l=t.sourceIndex[p.lower],e=t.sourceIndex[p.lock];
    REQUIRE(t.weights[p.upper][e]!=0 && t.weights[p.upper][e]==-t.weights[p.lower][e]);
    REQUIRE(src.rows[u].geometricError==0 && prep.rows[p.upper].geometricError!=0);
    const auto valid=[&](const auto& s,const auto& r,const auto& m,bool velocity){
        return certifyPreprocessedOpposedPair(s,r,m,p.upper,p.lower,dt,1,velocity);
    };
    REQUIRE(valid(src,prep,t,false) && valid(src,prep,t,true));
    auto bad=t;bad.weights[p.lock][u]=.125f;
    REQUIRE(!valid(src,prep,bad,false));
    bad=t;bad.weights[p.lower][e]=std::nextafter(t.weights[p.lower][e],1.f);
    REQUIRE(!valid(src,prep,bad,false));
    auto bounded=src;bounded.rows[e].maxImpulse=1;
    REQUIRE(!valid(bounded,prep,t,false));

    // Flip the sign *after* preprocessing. The inherited KEEPBIAS bit
    // makes this a velocity interval even though the spatial rows oppose.
    auto raw=src;
    raw.rows[u].geometricError=1;raw.rows[l].geometricError=-1;
    raw.rows[u].flags|=Px1DConstraintFlag::eKEEPBIAS;
    raw.rows[e].geometricError=-2/t.weights[p.upper][e];
    PreprocessMass mass;
    mass.invMass0=mass.invMass1=.5f;
    mass.sqrtInvInertia0=mass.sqrtInvInertia1=PxMat33(PxVec3(.5f,0,0),PxVec3(0,.5f,0),PxVec3(0,0,.5f));
    D6DriveRows out{};D6RowTransform map{};
    REQUIRE(preprocessD6Rows(raw,mass,Mode::HardOrthogonalize,out,map));
    REQUIRE(out.rows[p.upper].geometricError<0 && valid(raw,out,map,false) && !valid(raw,out,map,true));
    rejections+=4;
}

// Reconstruct all twelve components, including the locked row's contribution
// to the two unilateral rows. Solver row order need not be source row order.
btScalar projection(const Drive& d,const std::vector<btScalar>& lambda) {
    const auto& src=d.getSourceRows();
    const auto& prep=d.getPreparedRows();
    const auto& t=d.getRowTransform();
    const Pair p(src);
    std::array<float,D6DriveRows::Capacity> original{};
    for(int i=0;i<prep.count;++i)
        for(int j=0;j<src.count;++j)original[j]+=t.weights[i][j]*lambda.at(i);
    REQUIRE(original[p.upper]>=0 && original[p.lower]>=0);
    auto residual=0.f;
    for(auto field : {&Px1DConstraint::linear0,&Px1DConstraint::linear1,
                      &Px1DConstraint::angular0,&Px1DConstraint::angular1}){
        PxVec3 source(0),prepared(0);
        for(int j=0;j<src.count;++j)source+=(src.rows[j].*field)*original[j];
        for(int j=0;j<prep.count;++j)prepared+=(prep.rows[j].*field)*lambda.at(j);
        const auto difference=(source-prepared).magnitude();
        REQUIRE(difference<5.e-6f);
        residual=std::max(residual,difference);
    }
    ++projections;
    return residual;
}

enum class Trial { Plain,Interval,Mixed,WorldOff,JointOff,Shared,Row,Column,Poison };
struct Scenario { const char* name; Mode mode; Trial trial; };
struct Sample {
    int rows=0,actual=0;
    bool accepted=false;
    btScalar residual=0;
    std::vector<btScalar> full,received,rhs,initial,expanded;
};
btSemismoothNewtonSolver::Settings settings(){
    btSemismoothNewtonSolver::Settings s;
    s.m_absoluteTolerance=1.e-6f;s.m_relativeTolerance=0;
    return s;
}
struct Observer final : btMLCPSolverInterface {
    btSolveProjectedGaussSeidel pgs;
    btSemismoothNewtonSolver newton{settings()};
    const bool useNewton;
    const Trial trial;
    Sample phases[2];
    int count=0;
    explicit Observer(bool use,Trial t):useNewton(use),trial(t){}
    bool solveMLCP(const btMatrixXu& a,const btVectorXu& b,btVectorXu& x,
            const btVectorXu& lo,const btVectorXu& hi,const btAlignedObjectArray<int>& dep,
            int n,bool sparse=true) override {
        REQUIRE(count<2 && a.rows()>0);
        auto& sample=phases[count++];
        sample.actual=a.rows();
        for(int i=0;i<a.rows();++i){
            sample.rhs.push_back(b[i]);sample.initial.push_back(x[i]);
            for(int j=0;j<a.rows();++j)sample.received.push_back(a(i,j));
        }
        const bool ok=useNewton?newton.solveMLCP(a,b,x,lo,hi,dep,n,sparse):
                                pgs.solveMLCP(a,b,x,lo,hi,dep,n,sparse);
        REQUIRE(ok);
        if(useNewton)REQUIRE(newton.getStatistics().m_numSuccesses==unsigned(count));
        ++calls;
        // Only this deliberately corrupted candidate should invoke fallback.
        if(trial==Trial::Poison && count==1)x[0]=std::numeric_limits<float>::quiet_NaN();
        return ok;
    }
};

struct Audit final : TwoPhaseMLCP {
    Observer& test;
    Drive* primary=nullptr;
    int fast=0,dense=0;
    Audit(TwoPhaseContext& c,Observer& b):TwoPhaseMLCP(c,&b),test(b){}
    void createMLCP(const btContactSolverInfo& info) override {
        ++dense;TwoPhaseMLCPBase::createMLCP(info);
    }
    void createMLCPFast(const btContactSolverInfo& info) override {
        ++fast;TwoPhaseMLCPBase::createMLCPFast(info);
    }
    bool solveMLCP(const btContactSolverInfo& info) override {
        const int phase=int(m_velocityPhase);
        REQUIRE(test.count==phase && primary);
        auto& sample=test.phases[phase];
        sample.rows=m_A.rows();
        const auto& prep=primary->getPreparedRows();
        Pair pair(prep);
        std::vector<int> idx(prep.count,-1);
        int other=-1;
        for(int i=0;i<sample.rows;i++){
            auto* row=m_allConstraintPtrArray[i];
            if(row->m_originalContactPoint!=static_cast<btTypedConstraint*>(primary)){other=i;continue;}
            int pool=0;
            while(pool<m_tmpSolverNonContactConstraintPool.size() && row!=&m_tmpSolverNonContactConstraintPool[pool])++pool;
            REQUIRE(pool<m_tmpSolverNonContactConstraintPool.size());
            int start=pool;
            while(start && m_tmpSolverNonContactConstraintPool[start-1].m_originalContactPoint==row->m_originalContactPoint)--start;
            idx.at(pool-start)=i;
        }
        for(int i:idx)REQUIRE(i>=0);
        const int u=idx[pair.upper],l=idx[pair.lower];
        const Trial t=test.trial;
        const bool coupled=t==Trial::Shared || t==Trial::Row || t==Trial::Column;
        if(coupled){
            REQUIRE(other>=0 && m_A(u,other)!=m_A(other,u));
            REQUIRE(m_A(l,other)==-m_A(u,other) && m_A(other,l)==-m_A(other,u));
        }
        // Perturb exactly one cross coefficient, independently testing the
        // row and column checks on the same nonsymmetric production assembly.
        const bool perturb=t==Trial::Row || t==Trial::Column;
        const int a=t==Trial::Row?l:other,b=t==Trial::Row?other:l;
        const auto original=perturb?m_A(a,b):btScalar(0);
        if(perturb){
            REQUIRE(original!=0);
            m_A.setElem(a,b,std::nextafter(original,btScalar(0)));
            REQUIRE(m_A(a,b)!=original);
        }
        for(int i=0;i<sample.rows;i++)
            for(int j=0;j<sample.rows;j++)sample.full.push_back(m_A(i,j));
        const bool reduce=!perturb && t!=Trial::JointOff && t!=Trial::WorldOff &&
                          !(t==Trial::Interval && phase);
        const btVectorXu seed=m_x;
        sample.accepted=TwoPhaseMLCPBase::solveMLCP(info);
        REQUIRE(test.count==phase+1 && sample.actual==sample.rows-int(reduce));
        REQUIRE(sample.accepted==(t!=Trial::Poison || phase!=0));
        std::vector<int> kept;
        const int first=std::min(u,l),second=std::max(u,l);
        for(int i=0;i<sample.rows;i++)if(!reduce || i!=second)kept.push_back(i);
        for(int i=0;i<sample.actual;i++){
            const int k=kept.at(i);
            REQUIRE(sample.rhs[i]==m_b[k]);
            REQUIRE(sample.initial[i]==(reduce && k==first?seed[first]-seed[second]:seed[k]));
            for(int j=0;j<sample.actual;j++)
                REQUIRE(sample.received.at(i*sample.actual+j)==sample.full.at(k*sample.rows+kept[j]));
        }
        if(perturb)m_A.setElem(a,b,original);
        for(int i=0;i<sample.rows;i++){
            if(!sample.accepted)REQUIRE(m_x[i]==seed[i]);
            sample.expanded.push_back(m_x[i]);
        }
        if(reduce && sample.accepted)
            REQUIRE(m_x[u]>=0 && m_x[l]>=0 && (m_x[u]==0 || m_x[l]==0));
        if(t==Trial::Mixed){
            std::vector<btScalar> local;
            for(int i:idx)local.push_back(m_x[i]);
            REQUIRE(local[pair.upper]!=local[pair.lower]);
            sample.residual=projection(*primary,local);
        }
        return sample.accepted;
    }
};

struct Scene {
    TwoPhaseContext ctx;
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase bp;
    Observer observer;
    std::unique_ptr<btConstraintSolver> solver;
    TwoPhaseWorld world;
    btBoxShape shape{btVector3(.1f,.1f,.1f)};
    btRigidBody a{2,nullptr,&shape,btVector3(4,4,4)},b{2,nullptr,&shape,btVector3(4,4,4)},c{2,nullptr,&shape,btVector3(4,4,4)};
    std::unique_ptr<Drive> joint,link;
    Scene(const Scenario& test,bool newton,bool sequential=false,bool toggle=true):
        observer(newton,test.trial),
        solver(sequential?static_cast<btConstraintSolver*>(new TwoPhasePGS(ctx)):new Audit(ctx,observer)),
        world(ctx,&dispatcher,&bp,solver.get(),&config){
        const Trial t=test.trial;
        ctx.positionIterations=ctx.velocityIterations=100;
        ctx.reduceOpposedLimits=toggle && t!=Trial::WorldOff;
        world.setGravity(btVector3(0,0,0));
        world.getSolverInfo().m_solverMode=0;
        world.getSolverInfo().m_splitImpulse=false;
        D6Drive p;p.preprocessing=test.mode;p.allowPreprocessedPairReduction=toggle && t!=Trial::JointOff;
        p.axes[0].motion=LinearMotion::Limited;p.axes[0].lower=p.axes[0].upper=0;
        if(t==Trial::Mixed){
            p.axes[1].motion=LinearMotion::Locked;
            p.frame1=PxTransform(PxVec3(.25f,.125f,0));
            b.setCenterOfMassTransform(btTransform(btQuaternion::getIdentity(),btVector3(-.25f,-.0625f,0)));
        }
        if(t==Trial::Interval)
            b.setCenterOfMassTransform(btTransform(btQuaternion::getIdentity(),btVector3(.03125f,0,0)));
        if(t!=Trial::Row && t!=Trial::Column && t!=Trial::JointOff && t!=Trial::WorldOff)
            b.setLinearVelocity(btVector3(.5f,0,0));
        for(auto* body:{&a,&b,&c}){
            body->setFlags(0);body->setActivationState(DISABLE_DEACTIVATION);world.addRigidBody(body,0,0);
        }
        joint.reset(new Drive(ctx,a,b,p));world.addConstraint(joint.get(),true);
        if(!sequential)static_cast<Audit&>(*solver).primary=joint.get();
        if(t==Trial::Shared || t==Trial::Row || t==Trial::Column){
            D6Drive q;q.axes[0].motion=LinearMotion::Locked;q.massScale.linear0=.5f;
            link.reset(new Drive(ctx,b,c,q));world.addConstraint(link.get(),true);
        }
    }
    ~Scene(){
        if(link)world.removeConstraint(link.get());
        world.removeConstraint(joint.get());
        for(auto* body:{&c,&b,&a})world.removeRigidBody(body);
    }
    void run(){
        REQUIRE(world.stepSimulation(dt,0,dt)==1);
        REQUIRE(ctx.positionPhases==1 && ctx.velocityPhases==1 && ctx.completedFeedbackSubsteps==1);
    }
};
void array(const std::vector<btScalar>& v){
    for(size_t k=0;k<v.size();k++){if(k)csv<<'|';csv<<v[k];}
}
void exercise(const Scenario& test,bool newton,bool dense){
    label=test.name;gUseMatrixMultiply=dense;
    Scene scene(test,newton);scene.run();
    auto& audit=static_cast<Audit&>(*scene.solver);
    REQUIRE(audit.fast==int(!dense) && audit.dense==int(dense));
    REQUIRE(scene.observer.count==2);
    const auto& stats=audit.getReductionStatistics();
    const bool poison=test.trial==Trial::Poison;
    REQUIRE(audit.getNumFallbacks()==int(poison));
    REQUIRE(stats.failedReducedSolves==unsigned(poison) && stats.rejectedCandidates==unsigned(poison));
    if(poison)++fallbackCases;
    if(test.trial==Trial::Mixed)certificate(*scene.joint);
    unsigned reduced=0;
    for(int i=0;i<2;++i){
        const auto& r=scene.observer.phases[i];
        reduced+=r.rows-r.actual;
        csv<<label<<','<<(newton?"newton":"matrix_pgs")<<','<<(audit.dense?"multiply":"fast")
           <<','<<int(test.mode)<<','<<(i?"velocity":"position")<<','<<scene.joint->getSourceRows().count
           <<','<<scene.joint->getPreparedRows().count<<','<<r.rows<<','<<r.actual<<','<<int(r.accepted)
           <<','<<int(!r.accepted)<<','<<r.residual<<',';
        array(r.full);csv<<',';array(r.received);csv<<',';array(r.rhs);csv<<',';array(r.initial);csv<<',';array(r.expanded);csv<<'\n';
    }
    REQUIRE(stats.reducedSolves==reduced && stats.pairsRemoved==reduced);
}
std::vector<btScalar> sequential(Mode mode,bool toggle){
    label=toggle?"pgs_on":"pgs_off";
    Scene s({label,mode,Trial::Plain},false,true,toggle);s.run();
    const auto& d=*s.joint;
    REQUIRE(s.observer.count==0 && d.getSourceRows().count==2 && d.getPreparedRows().count==2);
    const Pair pair(d.getPreparedRows());
    std::vector<btScalar> values;
    for(int phase=0;phase<2;phase++){
        std::vector<btScalar> v;
        for(int index:{pair.upper,pair.lower}){
            const auto& row=d.diagnostics[index];
            v.push_back(phase?row.velocityImpulse:row.positionImpulse);
            REQUIRE(v.back()>=0);
            values.push_back(v.back());
        }
        REQUIRE(std::abs(v[0]-v[1])>.1f);
        csv<<label<<",two_phase_pgs,none,"<<int(mode)<<','<<(phase?"velocity":"position")<<",2,2,0,0,1,0,0,,,,,";
        array(v);csv<<'\n';
    }
    for(const auto* body:{&s.a,&s.b}){
        values.push_back(body->getCenterOfMassPosition().x());
        values.push_back(body->getLinearVelocity().x());
        REQUIRE(std::fabs(body->getLinearVelocity().x()-.25f)<1.e-6f);
    }
    ++pgsRuns;return values;
}
}
int main(int argc,char** argv)try{
    REQUIRE(argc==2);
    csv.exceptions(std::ios::badbit|std::ios::failbit);
    csv.open(argv[1]);csv<<std::setprecision(9);
    csv<<"case,backend,assembly,preprocessing,phase,source_rows,prepared_rows,group_rows,matrix_rows,accepted,fallback,projection_error,full_matrix,backend_matrix,rhs,seed,expanded_impulses\n";
    const Scenario cases[]={
        {"legacy",Mode::Legacy,Trial::Plain},{"sorted",Mode::SortOnly,Trial::Plain},
        {"off_center",Mode::Legacy,Trial::Interval},{"locked_offset",Mode::HardOrthogonalize,Trial::Mixed},
        {"slerp_offset",Mode::ImprovedSlerp,Trial::Mixed},{"world_gate",Mode::Legacy,Trial::WorldOff},
        {"joint_gate",Mode::ImprovedSlerp,Trial::JointOff},{"nonsymmetric",Mode::Legacy,Trial::Shared},
        {"one_ulp_row",Mode::Legacy,Trial::Row},{"one_ulp_column",Mode::Legacy,Trial::Column},
        {"poison_after_success",Mode::Legacy,Trial::Poison}};
    for(bool dense:{false,true})for(bool newton:{false,true})for(const auto& test:cases)
        exercise(test,newton,dense);
    for(Mode mode:{Mode::Legacy,Mode::SortOnly,Mode::HardOrthogonalize,Mode::ImprovedSlerp}){
        const auto off=sequential(mode,false);
        REQUIRE(sequential(mode,true)==off);
    }
    csv.close();
    std::printf("HISTORY CERTIFICATE PASS matrix_calls=%u injected_fallbacks=%u certificate_negatives=%u projections=%u pgs_runs=%u\n",
                calls,fallbackCases,rejections,projections,pgsRuns);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"certificate %s assembly=%d %s\n",label,int(gUseMatrixMultiply),e.what());return 1;
}
