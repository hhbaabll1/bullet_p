// Build in separate processes. The reference executable has no adapter
// headers and uses the two file-private selectors from the original project.
// Hex output retains signed zero and every significant bit for the FP32 cmp.
#include <btBulletDynamicsCommon.h>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#ifdef D6R_REFERENCE
#include "btPhysXMassSolver.cpp"
#include "btPhysXStoredImpulse.cpp"
#else
#include <d6r/detail.hpp>
#endif

namespace {
using Real = btScalar;
#ifdef D6R_REFERENCE
class Owner final : public btPhysXPhaseConstraint {
public:
    physxbridge::JointMassScale scales;
    Owner(physxbridge::TwoPhaseContext& c,btRigidBody& a,btRigidBody& b)
        : btPhysXPhaseConstraint(c,a,b) {}
    physxbridge::JointMassScale getMassScale() const override { return scales; }
    void concludeRow(btSolverConstraint&,int) override {}
    void finishRow(const btSolverConstraint&,int) override {}
    void getInfo1(btConstraintInfo1*) override {}
    void getInfo2(btConstraintInfo2*) override {}
    void setParam(int,btScalar,int) override {}
    btScalar getParam(int,int) const override { return 0; }
};
#endif

// Fixed xorshift32 stream with explicit sequencing across the two compilers.
struct Samples {
    uint32_t seed=0x29c36d8bU;
    Real value() {
        seed^=seed<<13;
        seed^=seed>>17;
        seed^=seed<<5;
        return Real(int(seed&65535)-32768)/Real(32768);
    }
    btVector3 vec(Real scale=1) {
        const Real x=value()*scale;
        const Real y=value()*scale;
        const Real z=value()*scale;
        return btVector3(x,y,z);
    }
};

// Scalar component oracle independent of Bullet's row and vector methods.
// Use the actual precision of each executable, including the intermediate
// rounding in each dot product and the separate A/B projections.
Real dot3(const btVector3& x,const btVector3& y) {
    return (x[0]*y[0]+x[1]*y[1])+x[2]*y[2];
}
using Values=Real[14];
void predict(Values& out,const btSolverConstraint& r,const btSolverBody& a,
             const btSolverBody& b,int mode,Real sa,Real sb) {
    const Real prev=r.m_appliedImpulse;
    const Real da=dot3(r.m_contactNormal1,a.m_deltaLinearVelocity)
                 +dot3(r.m_relpos1CrossNormal,a.m_deltaAngularVelocity);
    const Real db=dot3(r.m_contactNormal2,b.m_deltaLinearVelocity)
                 +dot3(r.m_relpos2CrossNormal,b.m_deltaAngularVelocity);
    const Real raw=((r.m_rhs-prev*r.m_cfm)-da*r.m_jacDiagABInv)-db*r.m_jacDiagABInv;
    const Real sum=prev+raw;
    const bool upper=sum>r.m_upperLimit,lower=sum<r.m_lowerLimit;
    const Real next=upper?r.m_upperLimit:lower?r.m_lowerLimit:sum;
    const Real increment=(mode==1 && !upper && !lower)?raw:next-prev;
    out[0]=next;
    out[1]=mode==3 ? increment/r.m_jacDiagABInv : Real(increment*(1.0/r.m_jacDiagABInv));
    for (int i=0;i<3;++i) {
        out[2+i]=a.m_deltaLinearVelocity[i]+((r.m_contactNormal1[i]*a.m_invMass[i])*sa)*increment;
        out[5+i]=a.m_deltaAngularVelocity[i]+r.m_angularComponentA[i]*increment;
        out[8+i]=b.m_deltaLinearVelocity[i]+((r.m_contactNormal2[i]*b.m_invMass[i])*sb)*increment;
        out[11+i]=b.m_deltaAngularVelocity[i]+r.m_angularComponentB[i]*increment;
    }
}
}

int main() {
    btSequentialImpulseConstraintSolver solver;
    const auto native=solver.getScalarConstraintRowSolverGeneric();
    solver.setConstraintRowSolverGeneric(native);
    const btVector3 unit(1,1,1);
    btSphereShape shape(1);
    btRigidBody bodyA(1,nullptr,&shape,unit),bodyB(1,nullptr,&shape,unit);
#ifdef D6R_REFERENCE
    physxbridge::TwoPhaseContext context;
    Owner owner(context,bodyA,bodyB);
#else
    btPoint2PointConstraint owner(bodyA,bodyB,btVector3(0,0,0),btVector3(0,0,0));
#endif
    std::puts("mode,sample,total,residual,ax,ay,az,awx,awy,awz,bx,by,bz,bwx,bwy,bwz");
    constexpr int samples=2048;
    for (int mode=1;mode<=3;++mode) {
        Samples rng;
        for (int n=0;n<samples;++n) {
            btSolverBody a{},b{};
            a.m_originalBody=&bodyA;
            b.m_originalBody=&bodyB;
            a.m_linearFactor=a.m_angularFactor=b.m_linearFactor=b.m_angularFactor=unit;
            a.m_invMass=unit*(Real(.25)+std::abs(rng.value()));
            b.m_invMass=unit*(Real(.5)+std::abs(rng.value()));
            const Real magnitude=std::ldexp(Real(1),n%23-11);
            a.m_deltaLinearVelocity=rng.vec(magnitude);
            a.m_deltaAngularVelocity=rng.vec(magnitude);
            b.m_deltaLinearVelocity=rng.vec(1/magnitude);
            b.m_deltaAngularVelocity=rng.vec(1/magnitude);
            btSolverConstraint row{};
            row.m_originalContactPoint=static_cast<btTypedConstraint*>(&owner);
            row.m_contactNormal1=rng.vec();
            row.m_contactNormal2=rng.vec();
            row.m_relpos1CrossNormal=rng.vec();
            row.m_relpos2CrossNormal=rng.vec();
            row.m_angularComponentA=rng.vec(Real(.375));
            row.m_angularComponentB=rng.vec(Real(1.875));
            row.m_appliedImpulse=rng.value();
            row.m_lowerLimit=-1;
            row.m_upperLimit=2;
            if(n%5==0) {row.m_lowerLimit=-4096;row.m_upperLimit=4096;}
            row.m_cfm=n%7 ? std::abs(rng.value()) : 0;
            row.m_rhs=rng.value()*Real(2);
            row.m_jacDiagABInv=Real(1)/Real(31)+std::abs(rng.value());
            const Real scales[]={1,0,Real(.1f),Real(1.75),Real(0x1p-65),Real(0x1p-28),Real(3.25),Real(.375)};
            Real sa=mode==3?scales[n%8]:1;
            Real sb=mode==3?scales[(n/8)%8]:1;
            if (n<16) {
                // Explicit rounding, first clamp, repeated saturation, and
                // a sub-offset multiplier applied to a zero velocity.
                a.m_invMass=b.m_invMass=unit;
                a.m_deltaLinearVelocity.setZero();
                b.m_deltaLinearVelocity.setZero();
                a.m_deltaAngularVelocity.setZero();
                b.m_deltaAngularVelocity.setZero();
                row.m_contactNormal1=btVector3(1,0,0);
                row.m_contactNormal2=btVector3(-1,0,0);
                row.m_cfm=0;
                row.m_jacDiagABInv=1;
                const Real sign=n%2 ? -1 : 1;
                row.m_lowerLimit=-2;
                row.m_upperLimit=2;
                row.m_appliedImpulse=sign*(n==4 || n==5 ? 2:1);
                row.m_rhs=sign*(n<2 ? std::ldexp(Real(1),-std::numeric_limits<Real>::digits-1) :
                                  n<6 ? Real(4): Real(-.25));
                if(n<6)sa=sb=1;
            }
#ifdef D6R_REFERENCE
            owner.scales.linear0=sa;
            owner.scales.linear1=sb;
#endif
            Values expected{};
            predict(expected,row,a,b,mode,sa,sb);
            Real residual;
#ifdef D6R_REFERENCE
            if(mode==3) {
                residual=physxbridge::scaledRow(a,b,row);
            } else if(mode==2) {
                physxbridge::StoredKernelScope scope(solver);
                residual=solver.getActiveConstraintRowSolverGeneric()(a,b,row);
            } else residual=native(a,b,row);
#else
            residual=d6r::apply(solver,a,b,row,mode,sa,sb);
#endif
            if(solver.getActiveConstraintRowSolverGeneric()!=native)return 2;
            Values actual={Real(row.m_appliedImpulse),residual};
            for(int i=0;i<3;++i) {
                actual[2+i]=a.m_deltaLinearVelocity[i];
                actual[5+i]=a.m_deltaAngularVelocity[i];
                actual[8+i]=b.m_deltaLinearVelocity[i];
                actual[11+i]=b.m_deltaAngularVelocity[i];
            }
            std::printf("%d,%d",mode,n);
            for(int i=0;i<14;++i) {
                if(!std::isfinite(actual[i]) || actual[i]!=expected[i]) {
                    std::fprintf(stderr,"mismatch mode=%d sample=%d field=%d got=%a expected=%a\n",
                                 mode,n,i,double(actual[i]),double(expected[i]));
                    return 1;
                }
                std::printf(",%a",double(actual[i]));
            }
            std::puts("");
        }
    }
    std::fprintf(stderr,"VECTOR PASS scalar=%zu rows=%d fields=%d\n",sizeof(Real),3*samples,3*samples*14);
    return std::ferror(stdout)?3:0;
}
