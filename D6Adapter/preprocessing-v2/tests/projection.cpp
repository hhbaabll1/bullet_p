// The linked original archive is the oracle. Only the device under test
// (row provider, V1 transform, V2 projector) is resolved from the plugin.
#define main policy_oracle_v1_main
#include "policy_oracle.cpp"
#undef main
#include "PhysXMixedImpulseBasis.h"
#include <d6p/map.h>
#include <algorithm>
#include <cmath>

namespace {
constexpr unsigned N=D6PREP_MAX_ROWS;
unsigned samples=0, projections=0, masked=0, cross=0, rectangular=0, rejected=0;
double worstAbs=0, worstScaled=0;
constexpr double tolerance=1e-5;

struct Reference {
    px::D6DriveRows source,active;
    px::D6RowTransform full,t;
    px::D6RowSelection selection;
};

Reference original(const D6BatchV1& raw,const D6MetricV1& m,unsigned mode,bool compact) {
    Reference r={};
    r.source=unpack(raw);
    px::PreprocessMass mass;
    mass.invMass0=m.inverse_mass[0]; mass.invMass1=m.inverse_mass[1];
    mass.sqrtInvInertia0=matrix(m.root[0]); mass.sqrtInvInertia1=matrix(m.root[1]);
    const auto& s=raw.mass_scale;
    mass.scales.linear0=s.linear0; mass.scales.linear1=s.linear1;
    mass.scales.angular0=s.angular0; mass.scales.angular1=s.angular1;
    CHECK(px::preprocessD6Rows(r.source,mass,px::PreprocessMode(mode),r.active,r.full));
    r.t=r.full;
    if (compact) CHECK(px::compactD6ZeroEqualities(r.source,r.active,r.t,r.active,r.t,r.selection));
    return r;
}

// Compare the twelve components of [J0, -J1]^T lambda, including both
// moments. Scale by the absolute term sum to allow for cancellation.
void checkImpulse(const Reference& ref,const float* active,const float* source) {
    for (int k=0;k<12;++k) {
        double lhs=0,rhs=0,scale=1;
        auto sum=[&](const px::D6DriveRows& batch,const float* lambda,double& result) {
            for (int i=0;i<batch.count;++i) {
                const auto& r=batch.rows[i];
                const auto& v=k<3?r.linear0:k<6?r.angular0:k<9?r.linear1:r.angular1;
                const double term=double(v[k%3])*lambda[i]*(k<6?1:-1);
                result+=term;
                scale+=std::abs(term);
            }
        };
        sum(ref.active,active,lhs);
        sum(ref.source,source,rhs);
        const double error=std::abs(lhs-rhs);
        worstAbs=std::max(worstAbs,error);
        worstScaled=std::max(worstScaled,error/scale);
        CHECK(error<=tolerance*scale);
    }
}

D6PInputV2 sample(unsigned n,unsigned phases,int sign) {
    D6PInputV2 x={};
    x.version=D6P_ABI_V2; x.size=sizeof(x); x.count=n; x.phases=phases;
    for (unsigned b=0;b<n;++b) {
        // Rotation by one distinguishes the permutation from its inverse.
        x.backend_to_active[b]=sign==1?(b+1)%n:n-1-b;
        for (unsigned f=0;f<3;++f)
            if (phases&(1u<<f))
                x.total[f][b]=sign*(b%2?-1.:1.)*(1+3*b+17*f)/11.;
    }
    return x;
}

void verify(const D6PApiV2& api,const D6PolicyPlanV1& p,const Reference& ref) {
    const unsigned n=unsigned(ref.active.count),m=unsigned(ref.source.count);
    CHECK(n==p.active.count && m==p.source.count && p.omitted==ref.selection.omittedMask);
    unsigned gone=0,mixed=0,kinds=0;
    int expected[N];
    std::fill_n(expected,N,-1);
    for (unsigned s=0;s<m;++s)
        if (p.omitted&(1u<<s)) gone|=1u<<ref.full.sourceIndex[s];
    for (unsigned i=0;i<n;++i) {
        const unsigned sortedIndex=p.omitted?unsigned(ref.selection.originalIndex[i]):i;
        CHECK(p.index[i]==sortedIndex && p.origin[i]==ref.t.sourceIndex[i]);
        expected[sortedIndex]=int(i);
        unsigned nnz=0;
        for (unsigned j=0;j<m;++j) {
            equal(ref.t.weights[i][j],p.weights[i][j]);
            if (ref.t.weights[i][j]==0) continue;
            ++nnz;
            if ((ref.active.rows[i].flags^ref.source.rows[j].flags)&D6_ANGULAR) kinds|=1u<<i;
        }
        if (nnz>1) mixed|=1u<<i;
    }
    cross+=unsigned(kinds!=0);
    rectangular+=unsigned(mixed && n<m && gone!=p.omitted);
    for (int sign:{1,-1}) for (unsigned phases:{1u,2u,4u,6u,7u}) {
        const auto x=sample(n,phases,sign);
        D6PResultV2 y;
        std::memset(&y,0xa5,sizeof(y));
        CHECK(api.project(&p,sizeof(p),&x,sizeof(x),&y,sizeof(y))==D6_OK);
        CHECK(y.version==D6P_ABI_V2 && y.size==sizeof(y) && y.phases==phases);
        CHECK(y.source_count==m && y.active_count==n && y.omitted_source_mask==gone);
        CHECK(y.mixed_mask==mixed && y.cross_kind_mask==kinds);
        for (unsigned s=0;s<N;++s) {
            CHECK(y.sorted_to_source[s]==(s<m?ref.full.sourceIndex[s]:-1));
            CHECK(y.sorted_to_active[s]==expected[s]);
            if (s<n) {
                const auto a=x.backend_to_active[s];
                CHECK(y.backend_to_active[s]==int(a) && y.active_to_backend[a]==int(s));
            } else CHECK(y.backend_to_active[s]==-1 && y.active_to_backend[s]==-1);
        }
        for (unsigned f=0;f<3;++f) {
            float a[N]={},filtered[N]={},src[N]={},force[N]={};
            if (phases&(1u<<f)) {
                for (unsigned b=0;b<n;++b) {
                    const unsigned i=x.backend_to_active[b];
                    a[i]=float(x.total[f][b]);
                    if (ref.active.rows[i].flags&D6_OUTPUT_FORCE) filtered[i]=a[i];
                }
                CHECK(px::mapD6SourceImpulses(ref.source,ref.active,ref.t,a,src));
                CHECK(px::mapD6SourceImpulses(ref.source,ref.active,ref.t,filtered,force));
                checkImpulse(ref,a,y.source[f]);
                checkImpulse(ref,filtered,y.filtered[f]);
                ++projections;
            }
            for (unsigned j=0;j<N;++j) {
                equal(a[j],y.active[f][j]);
                equal(src[j],y.source[f][j]);
                equal(force[j],y.filtered[f][j]);
                if (src[j]!=force[j] && j<m && (ref.source.rows[j].flags&D6_OUTPUT_FORCE)) ++masked;
            }
        }
        ++samples;
    }
}

void negative(const D6PApiV2& api,const D6PolicyPlanV1& valid) {
    const auto in=sample(valid.active.count,7,1);
    D6PResultV2 y,sentinel;
    std::memset(&sentinel,0xa5,sizeof(sentinel));
    auto bad=[&](const D6PolicyPlanV1& p,const D6PInputV2& x,
                 unsigned pb=sizeof(D6PolicyPlanV1),unsigned ib=sizeof(D6PInputV2),unsigned ob=sizeof(D6PResultV2)) {
        std::memcpy(&y,&sentinel,sizeof(y));
        CHECK(api.project(&p,pb,&x,ib,&y,ob)!=D6_OK);
        CHECK(!std::memcmp(&y,&sentinel,sizeof(y)));
        ++rejected;
    };
    bad(valid,in,sizeof(valid)-1);
    bad(valid,in,sizeof(valid),sizeof(in)-1);
    bad(valid,in,sizeof(valid),sizeof(in),sizeof(y)-1);
    auto p=valid;
#define BAD_PLAN(change) do { p=valid; p.change; bad(p,in); } while (0)
    BAD_PLAN(version=0);
    BAD_PLAN(size--);
    BAD_PLAN(mode=9);
    BAD_PLAN(source.count=N+1);
    BAD_PLAN(active.count=N+1);
    BAD_PLAN(active.rows[0].linear0.x+=1);
    BAD_PLAN(active.rows[1].flags^=D6_OUTPUT_FORCE);
    BAD_PLAN(origin[0]=p.origin[1]);
    BAD_PLAN(index[1]=0);
    BAD_PLAN(omitted=1u<<N);
    BAD_PLAN(omitted=1);
    BAD_PLAN(weights[0][0]=std::numeric_limits<float>::quiet_NaN());
    BAD_PLAN(weights[0][1]=1);
    BAD_PLAN(metric.inverse_mass[0]=-1);
#undef BAD_PLAN
    auto x=in;
#define BAD_INPUT(change) do { x=in; x.change; bad(valid,x); } while (0)
    BAD_INPUT(version=0);
    BAD_INPUT(size--);
    BAD_INPUT(count=N+1);
    BAD_INPUT(count--);
    BAD_INPUT(phases=0);
    BAD_INPUT(phases=8);
    BAD_INPUT(backend_to_active[0]=x.backend_to_active[1]);
    BAD_INPUT(backend_to_active[1]=x.count);
    BAD_INPUT(total[2][1]=std::numeric_limits<double>::quiet_NaN());
    BAD_INPUT(total[2][1]=std::numeric_limits<double>::max());
    BAD_INPUT(total[2][1]=std::numeric_limits<double>::min());
    // Phase 2 is processed last. Its finite float overflows only at T^t.
    CHECK(in.backend_to_active[1]==2 && valid.weights[2][0]==-2);
    BAD_INPUT(total[2][1]=std::numeric_limits<float>::max());
#undef BAD_INPUT
}

void witnesses(const D6PrepApiV1& prep,const D6PolicyApiV1& policy,const D6PApiV2& api) {
    const auto m=metric();
    const D6MassScale unit={1,1,1,1};
    auto raw=fixture(prep,Dependent,unit);
    D6PolicyPlanV1 p={};
    CHECK(policy.transform(&raw,&m,D6_PRE_ORTHOGONAL,0,0,&p)==D6_OK);
    negative(api,p);
    // Exact zero in row 2 admits a second representation with a singular T.
    // Forward projection must never depend on a basis inverse.
    auto ref=original(raw,m,D6_PRE_ORTHOGONAL,false);
    CHECK(p.classification[2]==D6_RESPONSE_EXACT_ZERO);
    for (unsigned j=0;j<raw.count;++j) p.weights[2][j]=ref.t.weights[2][j]=0;
    verify(api,p,ref);

    // [inequality, X, Y, 2X] -> [X, Y, (2X omitted), projected inequality].
    // The inequality mixes a reporting X lock with a non-reporting row.
    // Filtering in source space would give the wrong impulse on X.
    for (int i=3;i>0;--i) raw.rows[i]=raw.rows[i-1];
    raw.count=4;
    auto& r=raw.rows[0];
    r.kind=D6_ROW_UPPER; r.axis=2;
    r.solve_hint=physx::PxConstraintSolveHint::eINEQUALITY;
    r.flags=0; r.min_impulse=0;
    r.linear0=r.linear1={1,1,1};
    CHECK(policy.transform(&raw,&m,D6_PRE_ORTHOGONAL,1,0,&p)==D6_OK);
    CHECK(p.active.count==3 && p.omitted==4 && p.origin[2]==0 && p.index[2]==3);
    verify(api,p,original(raw,m,D6_PRE_ORTHOGONAL,true));
    CHECK(rectangular && masked);

    // Exercise the full ABI buffer with distinct synthetic row identities.
    raw.count=N;
    for (unsigned j=0;j<N;++j) {
        raw.rows[j]=r;
        raw.rows[j].kind=j/6;
        raw.rows[j].axis=int(j%6);
    }
    CHECK(policy.transform(&raw,&m,D6_PRE_LEGACY,0,0,&p)==D6_OK);
    verify(api,p,original(raw,m,D6_PRE_LEGACY,false));
}
}

// Replay the exact step 6 corpus against the separately linked original.
// Exercise every accepted batch in all four modes with compaction off/on.
void corpus(const char* path,const D6PrepApiV1& prep,const D6PolicyApiV1& policy,const D6PApiV2& api) {
    auto* file=std::fopen(path,"rb");CHECK(file);
    const auto m=metric();
    unsigned count=0,invalid=0,plans=0,forward=0,differences=0,empty=0;
    double worst=0;
    D6InputV1 x{};
    while(std::fread(&x,sizeof x,1,file)) {
        ++count;
        D6BatchV1 raw{};
        if(prep.prepare(&x,sizeof x,&raw,sizeof raw,N)!=D6_OK){++invalid;continue;}
        for(unsigned mode=0;mode<4;++mode)for(unsigned omit=0;omit<2;++omit) {
            ++plans;
            auto ref=original(raw,m,mode,omit);
            D6PolicyPlanV1 p{};
            CHECK(!policy.transform(&raw,&m,mode,omit,x.desc.limits_are_forces,&p));
            CHECK(int(p.active.count)==ref.active.count && p.omitted==ref.selection.omittedMask);
            for(unsigned i=0;i<p.active.count;++i) {
                compareRow(ref.active,i,p.active.rows[i]);
                CHECK(p.origin[i]==ref.t.sourceIndex[i]);
                for(unsigned j=0;j<raw.count;++j)equal(p.weights[i][j],ref.t.weights[i][j]);
            }
            if(!p.active.count)++empty;
            auto in=sample(p.active.count,p.active.count?7:0,plans%2?1:-1);
            D6PResultV2 result{};
            auto rc=api.project(&p,sizeof p,&in,sizeof in,&result,sizeof result);
            if(rc) {
                if(++differences<=12)std::fprintf(stderr,"case=%u mode=%u omit=%u rc=%d rows=%u\n",count,mode,omit,int(rc),raw.count);
                continue;
            }
            CHECK(result.transform_status==uint32_t(px::inspectD6ImpulseTransform(ref.source,ref.active,ref.t)));
            if(result.transform_status) {
                ++forward;
                CHECK(result.transform_status==uint32_t(px::D6ReuseStatus::TransformMismatch));
                std::printf("FORWARD_ONLY input=%u mode=%u compact=%u status=%u residual=%.9g\n",
                            count,mode,omit,result.transform_status,result.forward_residual);
                auto damaged=p;
                damaged.active.rows[0].geometric_error+=1.f;
                const auto sentinel=result;
                CHECK(api.project(&damaged,sizeof damaged,&in,sizeof in,&result,sizeof result)!=D6_OK);
                CHECK(!std::memcmp(&result,&sentinel,sizeof result));
            }
            worst=std::max(worst,result.forward_residual);
            for(unsigned phase=0;phase<3;++phase) {
                float a[N]={},z[N]={};
                for(unsigned b=0;b<p.active.count;++b)a[in.backend_to_active[b]]=float(in.total[phase][b]);
                CHECK(px::mapD6SourceImpulses(ref.source,ref.active,ref.t,a,z));
                for(unsigned j=0;j<raw.count;++j)equal(result.source[phase][j],z[j]);
                checkImpulse(ref,a,z);
            }
        }
    }
    CHECK(std::feof(file)&&std::ftell(file)==long(sizeof x*count)&&!std::fclose(file));
    std::printf("CORPUS inputs=%u invalid=%u plans=%u empty=%u forward_only=%u max_forward_residual=%.9g "
                "max_Jt_scaled=%.9g differences=%u\n",count,invalid,plans,empty,forward,worst,worstScaled,differences);
    CHECK(count==7696 && invalid==17 && plans==61432 && !differences);
}
int main(int argc,char** argv) try {
    CHECK(argc==2||argc==3);
    void* handle=dlopen(argv[1],RTLD_NOW|RTLD_LOCAL);
    if (!handle) throw std::runtime_error(dlerror());
    auto shader=reinterpret_cast<D6QueryFn>(dlsym(handle,D6PREP_ENTRY));
    auto query=reinterpret_cast<D6PolicyQueryFn>(dlsym(handle,D6_POLICY_ENTRY));
    auto q=reinterpret_cast<D6PQueryFn>(dlsym(handle,D6P_ENTRY));
    D6PrepApiV1 prep={};
    D6PolicyApiV1 policy={};
    D6PApiV2 api={};
    CHECK(shader && shader(D6PREP_ABI_V1,sizeof(prep),&prep)==D6_OK && prep.defaults && prep.prepare);
    CHECK(query && query(D6PREP_ABI_V1,sizeof(policy),&policy)==D6_OK && policy.transform);
    CHECK(q && q(D6P_ABI_V2,sizeof(api),&api)==D6_OK && api.project);
    CHECK(api.version==D6P_ABI_V2 && api.size==sizeof(api) && api.plan_bytes==sizeof(D6PolicyPlanV1));
    CHECK(api.input_bytes==sizeof(D6PInputV2) && api.result_bytes==sizeof(D6PResultV2));
    if(argc==3) {corpus(argv[2],prep,policy,api);CHECK(!dlclose(handle));return 0;}
    const auto before=api;
    CHECK(q(D6PREP_ABI_V1,sizeof(api),&api)==D6_ABI_MISMATCH);
    CHECK(q(D6P_ABI_V2,sizeof(api)-1,&api)==D6_BUFFER_SIZE);
    CHECK(!std::memcmp(&before,&api,sizeof(api)));
    const auto m=metric();
    const D6MassScale scales[]={{1,1,1,1},{.5f,.25f,1.5f,2},{0,0,1,.5f}};
    for (auto scale:scales) for (int k=LocksAndLimits;k<=Empty;++k) {
        const auto raw=fixture(prep,Fixture(k),scale);
        for (unsigned mode=0;mode<4;++mode) for (unsigned mask=0;mask<4;++mask) {
            const bool compact=mask&1,forces=mask&2;
            compare(policy,Fixture(k),raw,m,mode,compact,forces);
            D6PolicyPlanV1 p={};
            CHECK(policy.transform(&raw,&m,mode,compact,forces,&p)==D6_OK);
            verify(api,p,original(raw,m,mode,compact));
        }
    }
    CHECK(cases==336 && sorted && hard && diagonalized && omitted && retained && cross);
    witnesses(prep,policy,api);
    CHECK(dlclose(handle)==0);
    std::printf("PROJECTION PASS v1=%u witnesses=3 inputs=%u phases=%u bitwise=1 cross=%u mixed_rect=%u "
                "filtered_deltas=%u omitted=%u retained=%u atomic_errors=%u max_Jt_abs=%.9g "
                "max_Jt_scaled=%.9g scaled_limit=%.9g\n",
                cases,samples,projections,cross,rectangular,masked,omitted,retained,rejected,worstAbs,worstScaled,tolerance);
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); return 1; }
