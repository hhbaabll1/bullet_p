// Re-solve the unmodified DomainBridgeTest's round-trip float inputs.
// Cross only A, b and x0. Bounds and the D6 dependency vector are invariant.
#include "BulletDynamics/MLCPSolvers/btSemismoothNewtonSolver.h"
#include <cstdio>
#include <fstream>
#include <string>
#include <stdexcept>
#include <cmath>
constexpr int N=20;
struct Input {
    float a[N][N],b[N],lo[N],hi[N],seed[N];int n;
};
Input d[2][2][2]{};
#define VERIFY(x) if(!(x))throw std::runtime_error(#x)
void read(const char* path,int t){
    std::ifstream f(path);
    std::string line;
    while(std::getline(f,line)){
        if(line.compare(0,7,"matrix,"))continue;
        int k,p,i,j;float a,b,lo,hi,x;
        VERIFY(std::sscanf(line.c_str(),"matrix,%d,%d,%d,%d,%f,%f,%f,%f,%f",&k,&p,&i,&j,&a,&b,&lo,&hi,&x)==9);
        VERIFY((unsigned)k<2 && (unsigned)p<2 && (unsigned)i<N && (unsigned)j<N);
        Input& s=d[t][k][p];VERIFY(s.n++==i*N+j);
        s.a[i][j]=a;s.b[i]=b;s.lo[i]=lo;s.hi[i]=hi;s.seed[i]=x;
    }
}
int main(int argc,char** argv){
    VERIFY(argc==3 && sizeof(btScalar)==4);
    read(argv[1],0);read(argv[2],1);
    std::puts("assembly,phase,A,b,seed,changed_row,ok,status,linear,iterations,initial,residual,threshold");
    for(int k:{0,1})for(int p:{0,1}){
        const auto& l=d[0][k][p];const auto& r=d[1][k][p];
        VERIFY(l.n==N*N && r.n==N*N);
        for(int mat:{0,1})for(int rhs:{0,1})for(int seed:{0,1})for(int change=-1;change<N;change++){
            if(change>=0 && (mat!=rhs || rhs!=seed || l.seed[change]==r.seed[change]))continue;
            btMatrixXu A(N,N);A.setZero();
            btVectorXu b(N),x(N),lo(N),hi(N);btAlignedObjectArray<int> dep;dep.resize(N);
            for(int i=0;i<N;++i){
                VERIFY(l.lo[i]==r.lo[i] && l.hi[i]==r.hi[i]);
                dep[i]=-1;b[i]=d[rhs][k][p].b[i];lo[i]=l.lo[i];hi[i]=l.hi[i];
                x[i]=d[seed^(change==i)][k][p].seed[i];
                for(int j=0;j<N;++j)A.setElem(i,j,d[mat][k][p].a[i][j]);
            }
            btSemismoothNewtonSolver::Settings opts;opts.m_absoluteTolerance=1e-6f;opts.m_relativeTolerance=0;
            btSemismoothNewtonSolver solver(opts);
            bool ok=solver.solveMLCP(A,b,x,lo,hi,dep,100);
            const auto& s=solver.getStatistics();
            std::printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.9g,%.9g,%.9g\n",k,p,mat,rhs,seed,change,
                int(ok),int(s.m_lastStatus),int(s.m_lastLinearStatus),s.m_lastIterations,
                s.m_lastInitialResidualNorm,s.m_lastResidualNorm,s.m_lastResidualThreshold);
        }
    }
}
