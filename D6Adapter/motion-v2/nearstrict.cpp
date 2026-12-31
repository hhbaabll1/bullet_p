// Step 15. Test the public D6Y ABI against the original SDK oracle.
// The oracle classifies samples and supplies expectations only. Each solve
// starts from the independently specified rigid bodies and raw joint descriptor.
#define main old_near_sdk_main
#include "PGSNearSingularTest.cpp"
#undef main
#define D6Drive D6ApiDrive55
#define D6Limit D6ApiLimit55
#include "motion.h"
#undef D6Limit
#undef D6Drive
#include <stdexcept>

namespace near15 {
D6YApi engine{};
#define EXPECT15(x) do { if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__)); } while(0)
struct Error{
    unsigned n=0,unequal=0,excess=0;
    double maximum=0;
    void measure(double got,double ref,const char* field,bool relative=false){
        EXPECT15(std::isfinite(got) && std::isfinite(ref));
        const double delta=std::abs(got-ref);
        const double limit=relative?2e-5*std::abs(ref)+1e-32:2e-5;
        maximum=std::max(maximum,delta);++n;unequal+=got!=ref;
        if(delta>limit && ++excess<=3)
            std::fprintf(stderr,"case=%d %s got=%.17g ref=%.17g diff=%.17g bound=%.17g\n",
                         caseId,field,got,ref,delta,limit);
    }
};
struct Audit{
    Error motion,velocity,pose,coeff;
    void test(const Fixture& f,const Solved& ref,const D6YState* output,const D6YTrace& trace){
        EXPECT15(trace.source_count==1 && trace.count==1);
        const auto& t=trace.rows[0];
        auto packed=[&](const D6Vec3& v,const PxVec3& r,const char* name){
            coeff.measure(v.x,r.x,name,true);coeff.measure(v.y,r.y,name,true);coeff.measure(v.z,r.z,name,true);
        };
        packed(t.linear0,ref.row.lin0,"linear0");packed(t.linear1,ref.row.lin1,"linear1");
        packed(t.angular0,ref.row.ang0,"angular0");packed(t.angular1,ref.row.ang1,"angular1");
        coeff.measure(t.rhs,ref.row.constant,"rhs",true);
        coeff.measure(t.unbiased,ref.row.unbiasedConstant,"unbiased",true);
        coeff.measure(t.velocity_multiplier,ref.row.velMultiplier,"velMultiplier",true);
        coeff.measure(t.impulse_multiplier,ref.row.impulseMultiplier,"impulseMultiplier",true);
        coeff.measure(t.lower,ref.row.minImpulse,"lower",true);coeff.measure(t.upper,ref.row.maxImpulse,"upper",true);
        EXPECT15(std::isfinite(t.position_impulse) && std::isfinite(t.velocity_impulse));
        const int e=f.dynamicEnd;
        const auto& d=output[e];const auto& fixed=output[1-e];
        const auto vec=[](D6Vec3 v){return PxVec3(v.x,v.y,v.z);};
        EXPECT15((vec(fixed.pose.p)==PxVec3(0)) && fixed.pose.q.x==0 && fixed.pose.q.y==0 &&
                 fixed.pose.q.z==0 && fixed.pose.q.w==1 && (vec(fixed.angular)==PxVec3(0)) && (vec(fixed.linear)==PxVec3(0)));
        EXPECT15((vec(d.free_angular)==PxVec3(0)) && (vec(d.free_linear)==PxVec3(0)));
        EXPECT15((vec(d.linear)==PxVec3(0)) && (vec(d.position_linear)==PxVec3(0)));
        const auto w=vec(d.position_angular),final=vec(d.angular),p=vec(d.pose.p);
        for(int k=0;k<3;++k){
            motion.measure(w[k],ref.motion[e][k],"position angular");
            velocity.measure(final[k],ref.velocity[e][k],"final angular");
            pose.measure(p[k],ref.pose[e].p[k],"position");
        }
        const auto q=PxQuat(d.pose.q.x,d.pose.q.y,d.pose.q.z,d.pose.q.w);
        const auto& target=ref.pose[e].q;
        EXPECT15(q.isUnit() && target.isUnit());
        const auto actual=q.dot(target)<0?-q:q;
        pose.measure(actual.x,target.x,"qx");pose.measure(actual.y,target.y,"qy");
        pose.measure(actual.z,target.z,"qz");pose.measure(actual.w,target.w,"qw");
    }
    unsigned errors()const{return motion.excess+velocity.excess+pose.excess+coeff.excess;}
    void print(const char* name,unsigned n)const{
        EXPECT15(motion.n==3*n && velocity.n==3*n && pose.n==7*n && coeff.n==18*n);
        std::printf("D6Y_%s solves=%u motion=%u final=%u pose=%u coefficients=%u "
                    "max_motion=%.12g max_final=%.12g max_pose=%.12g max_coefficient=%.12g "
                    "unequal_motion=%u unequal_final=%u unequal_pose=%u unequal_coefficients=%u\n",
            name,n,motion.excess,velocity.excess,pose.excess,coeff.excess,motion.maximum,
            velocity.maximum,pose.maximum,coeff.maximum,motion.unequal,velocity.unequal,pose.unequal,coeff.unequal);
    }
} matrixAudit,retryAudit;

struct Input{
    D6YBody body[2]{};
    D6YJoint joint{};
    D6YStep step{};
    explicit Input(const Fixture& f){
        for(auto& b:body)b.pose.q.w=1;
        auto& active=body[f.dynamicEnd];active.inverse_mass=1;
        const auto inverse=f.inverseInertia();
        active.inverse_inertia={inverse.x,inverse.y,inverse.z};
        joint.a=0;joint.b=1;
        EXPECT15(engine.defaults(&joint.raw,sizeof joint.raw)==D6_OK);
        const auto raw=f.params();
        const auto q=raw.frame1.q;
        joint.raw.frame[1].q={q.x,q.y,q.z,q.w};
        joint.raw.angular_locked=f.mask;joint.raw.preprocessing=unsigned(f.mode);
        joint.raw.omit_zero_equalities=f.omit;
        joint.raw.limits_are_forces=1;
        step={D6Y_VERSION,sizeof(D6YStep),2,1,f.dt,8,8,D6Y_CONTINUE,body,&joint};
    }
};
void runCase(SDK& sdk,const Fixture& f,int sample){
    Input input(f);
    D6YState state[2];D6YTrace trace;
    std::memset(state,0x5a,sizeof state);std::memset(&trace,0xa5,sizeof trace);
    unsigned char beforeState[sizeof state],beforeTrace[sizeof trace];
    std::memcpy(beforeState,state,sizeof state);std::memcpy(beforeTrace,&trace,sizeof trace);
    // Observe D6Y before using the oracle for this case.
    const auto rc=engine.step(&input.step,sizeof input.step,state,2,&trace,1);
    Oracle oracle(sdk,f);PxVec3p offset;PxConstraintInvMassScale scale;
    const auto source=oracle.source(f.params(),offset,scale);
    const auto kind=classification(source,f);
    if(sample==2)EXPECT15(kind==RowResponseStatus::TinyPositive);
    if(sample==3)EXPECT15(kind==RowResponseStatus::Regular);
    const auto previous=matrixAudit.errors()+retryAudit.errors();
    if(kind==RowResponseStatus::Regular){
        if(rc!=D6_OK)std::fprintf(stderr,"case=%d expected regular got status=%d\n",caseId,rc);
        EXPECT15(rc==D6_OK);
        matrixAudit.test(f,solveSDK(f,oracle),state,trace);++regularCases;
    }else{
        const bool tiny=kind==RowResponseStatus::TinyPositive;
        EXPECT15(tiny || kind==RowResponseStatus::ZeroJacobianInconsistentHardEquality);
        if(rc!=(tiny?D6Y_TINY:D6Y_CONTRADICTORY))
            std::fprintf(stderr,"case=%d expected %s got status=%d\n",caseId,rowResponseStatusName(kind),rc);
        EXPECT15(rc==(tiny?D6Y_TINY:D6Y_CONTRADICTORY));
        EXPECT15(!std::memcmp(state,beforeState,sizeof state) && !std::memcmp(&trace,beforeTrace,sizeof trace));
        if(tiny)++tinyCases;else ++zeroCases;
        ++preserved;
        Fixture healthyCase=f;
        healthyCase.q=PxQuat(.2f,f.mask==2?PxVec3(0,1,0):PxVec3(0,0,1));
        Input retry(healthyCase);
        EXPECT15(engine.step(&retry.step,sizeof retry.step,state,2,&trace,1)==D6_OK);
        Oracle healthyOracle(sdk,healthyCase);
        retryAudit.test(healthyCase,solveSDK(healthyCase,healthyOracle),state,trace);
        ++retries;
    }
    EXPECT15(!sdk.errors.count && !failures);
    std::printf("D6Y_near,%d,%u,%d,%d,%d,%d,%.9g,%d,%s,%d,%u\n",caseId,f.mask,f.dynamicEnd,
                f.inertiaKind,int(f.mode),int(f.omit),double(f.dt),sample,rowResponseStatusName(kind),
                rc,matrixAudit.errors()+retryAudit.errors()-previous);
}
void runMatrix(SDK& sdk){
    for(unsigned mask:{4u,2u})for(int endpoint:{1,0})for(int inertia:{0,1}){
        Fixture base;base.mask=mask;base.dynamicEnd=endpoint;base.inertiaKind=inertia;
        const auto orientations=samples(sdk,base);EXPECT15(orientations.size()==7);
        for(auto mode:{PreprocessMode::Legacy,PreprocessMode::SortOnly,PreprocessMode::HardOrthogonalize,PreprocessMode::ImprovedSlerp})
            for(bool omit:{false,true})for(float dt:{1.f/60,.003f})for(int k=0;k<7;++k){
                auto f=base;f.mode=mode;f.omit=omit;f.dt=dt;f.q=orientations[k];
                runCase(sdk,f,k);++caseId;
            }
    }
    EXPECT15(caseId==896 && regularCases+tinyCases+zeroCases==896 && tinyCases && zeroCases && regularCases);
    EXPECT15(retries==tinyCases+zeroCases && retries==preserved && sdkSolves==896 && !failures && !sdk.errors.count);
    matrixAudit.print("regular",unsigned(regularCases));retryAudit.print("retry",unsigned(retries));
    EXPECT15(!matrixAudit.errors() && !retryAudit.errors());
}
}
int main()try{
    auto& api=near15::engine;
    EXPECT15(d6y_query(D6Y_VERSION,sizeof api,&api)==D6_OK);
    EXPECT15(api.version==D6Y_VERSION && api.size==sizeof api && api.body_bytes==sizeof(D6YBody) &&
             api.joint_bytes==sizeof(D6YJoint) && api.step_bytes==sizeof(D6YStep) &&
             api.state_bytes==sizeof(D6YState) && api.trace_bytes==sizeof(D6YTrace));
    {SDK sdk;near15::runMatrix(sdk);}
    std::printf("NEAR_D6Y PASS cases=%d regular=%d tiny=%d zero=%d preserved=%d retries=%d sdk_solves=%d "
                "motion=%u final=%u pose=%u coefficients=%u\n",
                caseId,regularCases,tinyCases,zeroCases,preserved,retries,sdkSolves,
                near15::matrixAudit.motion.excess,near15::matrixAudit.velocity.excess,
                near15::matrixAudit.pose.excess,near15::matrixAudit.coeff.excess);
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"NEAR_D6Y case=%d %s\n",caseId,e.what());return 1;}
