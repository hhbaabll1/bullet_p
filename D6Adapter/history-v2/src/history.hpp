#pragma once
#include <BulletDynamics/MLCPSolvers/btSolveProjectedGaussSeidel.h>
#include <BulletDynamics/MLCPSolvers/btSemismoothNewtonSolver.h>
#include <vector>
#include <limits>
extern bool gUseMatrixMultiply;

namespace historical {
// Observations are copies. The original solver owns every matrix it assembles.
struct Image {
    int n=0;
    std::vector<float> a,rhs,lo,hi,seed,sol;
    std::vector<int> dep;
    void begin(const btMatrixXu& A,const btVectorXu& b,const btVectorXu& x,
               const btVectorXu& l,const btVectorXu& h,const btAlignedObjectArray<int>& d){
        n=0;const int rows=A.rows();
        if(rows<=0 || rows>2048 || A.cols()!=rows || b.rows()!=rows ||
           x.rows()!=rows || l.rows()!=rows || h.rows()!=rows || d.size()!=rows)return;
        a.resize(size_t(rows)*rows);
        rhs.resize(rows);lo.resize(rows);hi.resize(rows);seed.resize(rows);
        sol.resize(rows);dep.resize(rows);
        for(int i=0;i<rows;++i){
            rhs[i]=b[i];lo[i]=l[i];hi[i]=h[i];seed[i]=sol[i]=x[i];dep[i]=d[i];
            for(int j=0;j<rows;++j)a[size_t(i)*rows+j]=A(i,j);
        }
        n=rows;
    }
    void end(const btVectorXu& x){
        if(n!=x.rows()){n=0;return;}
        for(int i=0;i<n;++i)sol[i]=x[i];
    }
};
struct Observer final : btMLCPSolverInterface {
    D6HOptions opt;
    D6HTrace trace{};
    Image image[2][2];
    unsigned phase=0;
    btSolveProjectedGaussSeidel projected;
    btSemismoothNewtonSolver newton;
    static btSemismoothNewtonSolver::Settings settings(const D6HOptions& o){
        btSemismoothNewtonSolver::Settings s;
        if(o.custom_newton){
            if(o.backend!=D6H_NEWTON || o.custom_newton!=1 || !std::isfinite(o.atol) || !(o.atol>=0) ||
               !(o.rtol>=0 && o.rtol<1) || o.line_search_iterations<1 || !(o.armijo>0 && o.armijo<.5f) ||
               !(o.pivot_tolerance>0 && o.pivot_tolerance<1) || !(o.residual_tolerance>=0 && o.residual_tolerance<1))
                throw std::invalid_argument("invalid Newton settings");
            s.m_absoluteTolerance=o.atol;s.m_relativeTolerance=o.rtol;
            s.m_maxLineSearchIterations=o.line_search_iterations;s.m_armijoCoefficient=o.armijo;
            s.m_linearSettings.m_relativePivotTolerance=o.pivot_tolerance;
            s.m_linearSettings.m_relativeResidualTolerance=o.residual_tolerance;
        }
        return s;
    }
    explicit Observer(D6HOptions options):opt(options),newton(settings(options)) {
        if(!std::isfinite(opt.pgs_threshold) || opt.pgs_threshold<0 ||
           (opt.pgs_threshold!=0 && opt.backend!=D6H_MATRIX_PGS))
            throw std::invalid_argument("invalid matrix PGS residual threshold");
        projected.m_leastSquaresResidualThreshold=opt.pgs_threshold;
        if(opt.version!=D6H_ABI_V2 || opt.size!=sizeof opt || opt.backend>D6H_NEWTON ||
           opt.assembly>1 || opt.reduce>1 || opt.capture>1 || (!opt.backend && opt.assembly))
            throw std::invalid_argument("unsupported history options");
        gUseMatrixMultiply=opt.assembly==D6H_MULTIPLY;
        clear();
    }
    void clear(){
        trace={};trace.version=D6H_ABI_V2;trace.size=sizeof trace;
        trace.backend=opt.backend;trace.assembly=opt.assembly;
        for(auto& p:image)for(auto& m:p)m.n=0;
    }
    bool solveMLCP(const btMatrixXu& A,const btVectorXu& b,btVectorXu& x,const btVectorXu& lo,
                   const btVectorXu& hi,const btAlignedObjectArray<int>& dep,int budget,bool sparse=true) override {
        auto& p=trace.phase[phase];
        ++p.calls;p.backend_rows=A.rows();
        auto& m=image[phase][D6H_BACKEND];
        if(opt.capture)m.begin(A,b,x,lo,hi,dep);
        bool ok=false;
        if(opt.backend==D6H_NEWTON){
            ok=newton.solveMLCP(A,b,x,lo,hi,dep,budget,sparse);
            const auto& s=newton.getStatistics();
            p.initial_residual=s.m_lastInitialResidualNorm;p.threshold=s.m_lastResidualThreshold;
            p.newton_status=s.m_lastStatus;p.newton_iterations=s.m_lastIterations;
            p.newton_residual=s.m_lastResidualComputed?s.m_lastResidualNorm:0;
        }else{
            ok=projected.solveMLCP(A,b,x,lo,hi,dep,budget,sparse);
        }
        if(opt.capture)m.end(x);
        p.solver_status=ok?1u:2u;
        if(!ok)++p.failed;
        return ok;
    }
    D6Status read(const wire::Command& c,wire::Reply& r){
        if(c.phase>1 || c.space>1)return D6_INVALID;
        const auto& m=image[c.phase][c.space];
        if(!m.n)return D6H_NO_CALL;
        const auto i=c.row,j=c.col;
        if(i>=unsigned(m.n)||j>=unsigned(m.n))return D6_INVALID;
        D6HCell cell{D6H_ABI_V2,sizeof(D6HCell),uint32_t(m.n),m.a[i*unsigned(m.n)+j],
                      m.rhs[i],m.lo[i],m.hi[i],m.seed[i],m.sol[i],m.dep[i]};
        r.put(cell);
        return D6_OK;
    }
};
class Matrix final : public physxbridge::TwoPhaseMLCP {
    Observer& obs;
    void createMLCP(const btContactSolverInfo& info) override {
        ++obs.trace.multiply;
        physxbridge::TwoPhaseMLCPBase::createMLCP(info);
    }
    void createMLCPFast(const btContactSolverInfo& info) override {
        ++obs.trace.fast;
        physxbridge::TwoPhaseMLCPBase::createMLCPFast(info);
    }
    bool solveMLCP(const btContactSolverInfo& info) override {
        const unsigned k=m_velocityPhase?D6H_VELOCITY:D6H_POSITION;
        obs.phase=k;
        auto& p=obs.trace.phase[k];
        p.full_rows=m_A.rows(); p.backend_rows=0;p.valid=0;p.solver_status=0;
        auto& m=obs.image[k][D6H_ORIGINAL];
        obs.image[k][D6H_BACKEND].n=0;
        if(obs.opt.capture)m.begin(m_A,m_b,m_x,m_lo,m_hi,m_limitDependencies);
        const bool ok=physxbridge::TwoPhaseMLCPBase::solveMLCP(info);
        if(obs.opt.capture)m.end(m_x);
        p.valid=ok && p.backend_rows>0;
        return ok;
    }
public:
    Matrix(physxbridge::TwoPhaseContext& c,Observer& o):TwoPhaseSolver(c,&o),obs(o){}
    void reset(){setNumFallbacks(0);resetReductionStatistics();}
    void finish(){
        const auto& stats=getReductionStatistics();
        auto& t=obs.trace;
        t.fallbacks=getNumFallbacks();
        t.reduced_solves=stats.reducedSolves;t.pairs_removed=stats.pairsRemoved;
        t.failed_reductions=stats.failedReducedSolves;t.rejected_candidates=stats.rejectedCandidates;
    }
};
struct Engine {
    Observer observer;
    std::unique_ptr<btConstraintSolver> solver;
    Matrix* matrix=nullptr;
    Engine(physxbridge::TwoPhaseContext& c,D6HOptions o):observer(o){
        c.reduceOpposedLimits=bool(o.reduce);
        if(o.backend){
            matrix=new Matrix(c,observer);solver.reset(matrix);
        }else solver.reset(new physxbridge::TwoPhasePGS(c));
    }
    void begin(){
        observer.clear();
        if(matrix)matrix->reset();
    }
    D6Status finish(unsigned pos,unsigned vel){
        auto& t=observer.trace;
        if(matrix)matrix->finish();
        t.position_phases=pos;t.velocity_phases=vel;t.submitted=1;
        if(t.fallbacks || t.failed_reductions || t.rejected_candidates || t.phase[0].failed || t.phase[1].failed)
            return D6H_FALLBACK;
        return D6_OK;
    }
};
}
