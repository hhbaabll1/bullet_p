// Included once by the private host world translation unit.
#include <d6block/solve.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <vector>

namespace d6block {
Scope*& Scope::top() noexcept {
    static thread_local Scope* current=nullptr;
    return current;
}
namespace {
using Body=btRigidBody;
struct Equation {
    Body* body[2];
    double j[2], b, prior;
    btSolverConstraint* si;
    bool d6;
    int axis;
};
double massProduct(const Equation& x,const Equation& y) {
    double sum=0;
    for(int k=0;k<2;++k) for(int l=0;l<2;++l)
        if(x.body[k] && x.body[k]==y.body[l])
            sum+=x.j[k]*y.j[l]*double(x.body[k]->getInvMass());
    return sum;
}
int axisOf(const btVector3& v) {
    for(int k=0;k<3;++k)
        if(btFabs(v[k])==1 && v[(k+1)%3]==0 && v[(k+2)%3]==0)return k;
    return -1;
}
bool eligible(Body* b) {
    if(!b || b->isKinematicObject())return false;
    if(!b->getInvMass())return b->isStaticObject() && b->getLinearVelocity().isZero();
    return b->isActive() && b->getInvMass()>0 && std::isfinite(double(b->getInvMass())) &&
        b->getLinearFactor()==btVector3(1,1,1);
}
class FirstVisit {
    struct Edit { btSolverConstraint* row; btScalar old,value; };
    std::vector<Edit> edits;
    Counts* counts=nullptr;
    static constexpr int capacity=12;
    void reduce(const std::vector<Equation*>& group) {
        if(group.size()<3 || group.size()>capacity)return;
        const int n=int(group.size()), m=n-1;
        int d6=0;
        for(int i=0;i<n;++i){
            if(bool(group[i]->si)!=(i<m))return; // exactly one final TGS equation
            d6+=group[i]->d6;
        }
        if(!d6 || d6==m)return; // require a native point and a PGS D6
        double a[capacity][capacity],b[capacity],pred[capacity],scale=0;
        btScalar rhs[capacity];
        for(int i=0;i<n;++i){
            auto& row=*group[i];
            b[i]=row.b;
            for(int k=0;k<n;++k)a[i][k]=massProduct(row,*group[k]);
            if(!(a[i][i]>0) || !std::isfinite(b[i]))return;
            if(row.si && std::abs(a[i][i]*row.si->m_jacDiagABInv-1)>2e-6)return;
            scale=std::max(scale,a[i][i]);
        }
        // Reverse Schur elimination. No row visit, impulse, or body write here.
        for(int k=m;k>=0;--k){
            if(!(a[k][k]>scale*1e-6))return;
            for(int i=0;i<k;++i){
                const double ratio=a[i][k]/a[k][k];
                for(int j=0;j<k;++j)a[i][j]-=ratio*a[k][j];
                b[i]-=ratio*b[k];
            }
        }
        // Predict only the SI prefix. Restore the lower triangle consumed by
        // the normal SI kernel. TGS computes the last unknown itself.
        for(int i=0;i<m;++i){
            double previous=group[i]->prior;
            for(int j=0;j<i;++j){
                b[i]-=a[i][j]*pred[j];
                previous+=massProduct(*group[i],*group[j])*pred[j];
            }
            pred[i]=b[i]/a[i][i];
            const double v=pred[i]+previous*group[i]->si->m_jacDiagABInv;
            if(!std::isfinite(v) || std::abs(v)>1e20 || std::abs(pred[i])>1e20)return;
            rhs[i]=btScalar(v);
        }
        for(int i=0;i<m;++i){
            auto* s=group[i]->si;
            edits.push_back({s,s->m_rhs,rhs[i]});
        }
        ++counts->blocks;counts->siRows+=m;++counts->tgsRows;
    }
public:
    FirstVisit()=default;
    FirstVisit(const FirstVisit&)=delete;
    FirstVisit& operator=(const FirstVisit&)=delete;
    ~FirstVisit(){
        for(auto& e:edits)e.row->m_rhs=e.old;
        if(counts)counts->restores+=edits.size();
    }
    template<class SI,class Rows,class Bodies,class Order>
    void prepare(Counts& stats, SI& joints,Rows& rows,Bodies& bodies,Order& order,
                 btAlignedObjectArray<btSolverBody>& pool,bool restarted) {
        counts=&stats;
        std::vector<Equation> eq;
        eq.reserve(joints.size()+rows.size());
        // Reject the entire batch if another direction, response policy or
        // lever arm could couple otherwise independent Cartesian systems.
        for(int i=0;i<joints.size();++i){
            auto& r=joints[i];
            auto* c=static_cast<btTypedConstraint*>(r.m_originalContactPoint);
            if(!c)return;
            const bool d6=c->getConstraintType()==PHYSX_D6_CONSTRAINT_TYPE;
            if(!d6 && c->getConstraintType()!=POINT2POINT_CONSTRAINT_TYPE)return;
            auto* x=&c->getRigidBodyA();auto* y=&c->getRigidBodyB();
            const int k=axisOf(r.m_contactNormal1);
            if(!eligible(x)||!eligible(y)||k<0||r.m_contactNormal2!=-r.m_contactNormal1||
               !r.m_relpos1CrossNormal.isZero()||!r.m_relpos2CrossNormal.isZero()||
               r.m_linearResponseOffsetA!=0||r.m_linearResponseOffsetB!=0||
               r.m_cfm!=0||(!restarted && btScalar(r.m_appliedImpulse)!=0)||!(r.m_jacDiagABInv>0)||
               !std::isfinite(double(r.m_jacDiagABInv))||
               !(r.m_lowerLimit<=-1e30 && r.m_upperLimit>=1e30)||
               r.m_overrideNumSolverIterations<1)return;
            // Restart retains the native and TGS reactions. Work in increments
            // relative to the current pool, never seed or restore D6 impulse.
            double prior=0;
            if(restarted)prior=double(r.m_contactNormal1.dot(pool[r.m_solverBodyIdA].getDeltaLinearVelocity()))+
                double(r.m_contactNormal2.dot(pool[r.m_solverBodyIdB].getDeltaLinearVelocity()));
            eq.push_back({{x,y},{double(r.m_contactNormal1[k]),double(r.m_contactNormal2[k])},
                double(r.m_rhs)/r.m_jacDiagABInv-prior,prior,&r,d6,k});
        }
        for(int t=0;t<order.size();++t){
            auto& r=rows[order[t]];
            const auto& s=r.source;
            if(!r.owner || r.owner->getConstraintType()!=PHYSX_FIXED_CONSTRAINT_TYPE ||
               s.m_spring || (!restarted && r.impulse!=0))return;
            if(s.m_angular && s.m_linearA.isZero() && s.m_linearB.isZero())continue;
            auto* x=bodies[r.bodyA].body;auto* y=bodies[r.bodyB].body;
            const int k=axisOf(s.m_linearA);
            if(!eligible(x)||!eligible(y)||k<0||s.m_linearB!=-s.m_linearA||
               !s.m_angularA.isZero()||!s.m_angularB.isZero()||
               !r.initialRA.isZero()||!r.initialRB.isZero()||
               !r.angularOffsetA.isZero()||!r.angularOffsetB.isZero()||
               r.linearScaleA!=1||r.linearScaleB!=1||r.velocityMultiplier!=-1||
               !(s.m_minImpulse<=-1e30 && s.m_maxImpulse>=1e30))return;
            if(restarted && s.m_keepBias)return;
            const btScalar bias=restarted ? btScalar(0) : btClamped(r.initialBias,(s.m_solveHint&1)?-SIMD_INFINITY:-r.maxBias,r.maxBias);
            auto velocity=[&](Body* body){
                if(!restarted || !body->getInvMass())return btVector3(body->getLinearVelocity());
                const int id=body->getCompanionId();
                if(id<0 || id>=pool.size() || pool[id].m_originalBody!=body)
                    return btVector3(std::numeric_limits<btScalar>::quiet_NaN(),0,0);
                auto& v=pool[id];
                return v.m_linearVelocity+v.m_externalForceImpulse+v.getDeltaLinearVelocity();
            };
            const double b=double(bias)+r.targetVelocity-double(s.m_linearA.dot(velocity(x)))-
                double(s.m_linearB.dot(velocity(y)));
            eq.push_back({{x,y},{double(s.m_linearA[k]),double(s.m_linearB[k])},b,0,nullptr,false,k});
        }
        std::vector<int> parent(eq.size());
        std::unordered_map<Body*,int> seen[3];
        auto root=[&](int i){
            while(i!=parent[i]){parent[i]=parent[parent[i]];i=parent[i];}
            return i;
        };
        for(int i=0;i<int(eq.size());++i){
            parent[i]=i;
            for(auto* body:eq[i].body)if(body->getInvMass()){
                auto pair=seen[eq[i].axis].emplace(body,i);
                if(!pair.second)parent[root(i)]=root(pair.first->second);
            }
        }
        std::vector<std::vector<Equation*>> groups(eq.size());
        for(int i=0;i<int(eq.size());++i)groups[root(i)].push_back(&eq[i]);
        for(const auto& g:groups)reduce(g);
        for(auto& e:edits)e.row->m_rhs=e.value;
    }
};
} // anonymous
} // namespace d6block
