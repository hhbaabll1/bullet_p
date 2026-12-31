// Independent C ABI client. The oracle uses the original, concurrently loaded V1 DSO.
#include <d6x/api.h>
#include <dlfcn.h>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace {
#define CHECK(e) do { if (!(e)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#e); } } while (0)
template<class T> bool same(const T& a,const T& b) {
    return std::memcmp(&a,&b,sizeof(T))==0;
}
// Failure must preserve every output byte, even if a valid sample preceded it.
template<class T> struct Guard {
    T value,prior;
    Guard() {
        std::memset(&value,0x5a,sizeof(value));
        std::memcpy(&prior,&value,sizeof(value));
    }
    void unchanged() const { CHECK(same(value,prior)); }
};

struct Test {
    D6PrepApiV1 source{};
    D6PolicyApiV1 oracle{};
    D6XApiV2 api{};
    D6XPolicyV2 policy{};
    D6XHandle module=0,session=0;
    D6MetricV1 metric{};

    void open(const char* path,void* lib) {
        auto prep=reinterpret_cast<D6QueryFn>(dlsym(lib,D6PREP_ENTRY));
        auto query=reinterpret_cast<D6PolicyQueryFn>(dlsym(lib,D6_POLICY_ENTRY));
        CHECK(prep && prep(D6PREP_ABI_V1,sizeof(source),&source)==D6_OK);
        CHECK(query && query(D6PREP_ABI_V1,sizeof(oracle),&oracle)==D6_OK);
        CHECK(d6x_query(D6X_ABI_V2,sizeof(api),&api)==D6_OK);
        CHECK(api.open(path,uint32_t(std::strlen(path)),&module)==D6_OK);
        D6XHandle basic=0;
        CHECK(api.acquire(module,0,&basic)==D6_OK);
        CHECK(api.extension(basic,D6X_EXT_POLICY,D6X_ABI_V2,sizeof(policy),&policy)==D6_UNSUPPORTED);
        CHECK(api.release(basic)==D6_OK);
        CHECK(api.acquire(module,D6X_ADVANCED,&session)==D6_OK);
        CHECK(api.extension(session,D6X_EXT_POLICY,D6X_ABI_V2,sizeof(policy),&policy)==D6_OK);
        CHECK(policy.version==D6X_ABI_V2 && policy.size==sizeof(policy));
        CHECK(policy.metric_bytes==sizeof(metric) && policy.plan_bytes==sizeof(D6PolicyPlanV1));
        CHECK(policy.coefficient_bytes==sizeof(D6CoefficientsV1) && policy.context_bytes==sizeof(D6ReuseContextV1));
        CHECK(policy.cache_bytes==sizeof(D6CacheV1) && policy.candidate_bytes==sizeof(D6CandidateV1));
        CHECK(policy.transform && policy.coefficients && policy.capture && policy.predict);
        metric.inverse_mass[1]=1;
        metric.local[1]={1,1,1};
        metric.inertia[1][0]=metric.root[1][0]={1,0,0};
        metric.inertia[1][1]=metric.root[1][1]={0,1,0};
        metric.inertia[1][2]=metric.root[1][2]={0,0,1};
    }
    D6BatchV1 build(const D6InputV1& input) const {
        D6BatchV1 x{},y{};
        CHECK(source.prepare(&input,sizeof(input),&x,sizeof(x),D6PREP_MAX_ROWS)==D6_OK);
        CHECK(api.prepare(session,&input,sizeof(input),&y,sizeof(y),D6PREP_MAX_ROWS)==D6_OK);
        CHECK(same(x,y));
        return y;
    }
    D6PolicyPlanV1 transform(const D6BatchV1& raw,uint32_t mode) const {
        D6PolicyPlanV1 x{},y{};
        CHECK(oracle.transform(&raw,&metric,mode,0,1,&x)==D6_OK);
        CHECK(policy.transform(session,&raw,sizeof(raw),&metric,sizeof(metric),mode,0,1,&y,sizeof(y))==D6_OK);
        CHECK(same(x,y));
        return y;
    }
    void faults(const D6BatchV1& raw,const D6PolicyPlanV1& p,const D6ReuseContextV1& c,
                const D6CacheV1& h,D6Status expected) const {
        const bool shortBuffer=expected==D6_BUFFER_SIZE;
        Guard<D6PolicyPlanV1> plan;
        Guard<D6CoefficientsV1> constants;
        Guard<D6CacheV1> cache;
        Guard<D6CandidateV1> seed;
        D6ReuseResult reason=-17;
        const float vel=-2;
        CHECK(policy.transform(session,&raw,sizeof(raw),&metric,sizeof(metric)-shortBuffer,D6_PRE_LEGACY,0,1,
                               &plan.value,sizeof(plan.value))==expected);
        CHECK(policy.coefficients(session,&raw.rows[0],sizeof(D6RowV1),c.dt,1,0,0,
                                  &constants.value,sizeof(constants.value)-shortBuffer)==expected);
        CHECK(policy.capture(session,&p,sizeof(p),&c,sizeof(c)-shortBuffer,nullptr,&vel,1,
                             &cache.value,sizeof(cache.value),&reason)==expected);
        CHECK(reason==-17);
        CHECK(policy.predict(session,&h,sizeof(h),&p,sizeof(p),&c,sizeof(c),
                             &seed.value,sizeof(seed.value)-shortBuffer,&reason)==expected);
        CHECK(reason==-17);
        plan.unchanged(); constants.unchanged(); cache.unchanged(); seed.unchanged();
    }
    void exercise() {
        D6InputV1 input{},ref{};
        CHECK(source.defaults(&ref,sizeof(ref))==D6_OK);
        CHECK(api.defaults(session,&input,sizeof(input))==D6_OK && same(input,ref));
        input.desc.axis[0].drive={0,128,16,0,1};
        const auto raw=build(input);
        CHECK(raw.count==1 && raw.rows[0].kind==D6_ROW_DRIVE);
        const auto p=transform(raw,D6_PRE_LEGACY);
        D6ReuseContextV1 c{};
        c.version=D6PREP_ABI_V1; c.size=sizeof(c);
        c.owner=(UINT64_C(1)<<36)+601; c.epoch=3; c.revision=7; c.substep=11;
        c.dt=.125f; c.position_iterations=4; c.velocity_iterations=1;
        const auto& row=p.active.rows[0];
        D6CoefficientsV1 u{},v{};
        CHECK(oracle.coefficients(&row,c.dt,p.response[0],.25f,0,&u)==D6_OK);
        CHECK(policy.coefficients(session,&row,sizeof(row),c.dt,p.response[0],.25f,0,&v,sizeof(v))==D6_OK);
        CHECK(same(u,v) && v.inverse_diagonal>0);
        Guard<D6CoefficientsV1> bad;
        CHECK(policy.coefficients(session,&row,sizeof(row),0,1,0,0,&bad.value,sizeof(bad.value))!=D6_OK);
        bad.unchanged();

        // Reuse the nontrivial off-centre two-axis fixture from the V1 policy tests.
        ref.desc.axis[0].motion=ref.desc.axis[1].motion=D6_LOCKED;
        ref.desc.frame[1].p={1,1,0};
        const auto hard=build(ref);
        const auto mixed=transform(hard,D6_PRE_ORTHOGONAL);
        CHECK(mixed.active.count==2 && mixed.weights[1][0]==.5f);
        transform(hard,D6_PRE_SORT);
        ref=input;
        ref.desc.angular_config=D6_SLERP;
        ref.desc.slerp={0,8,32,1,1}; ref.desc.angular_velocity={1,-2,3};
        CHECK(transform(build(ref),D6_PRE_IMPROVED_SLERP).active.count==4);
        Guard<D6PolicyPlanV1> invalid;
        CHECK(policy.transform(session,&hard,sizeof(hard),&metric,sizeof(metric),99,0,1,
                               &invalid.value,sizeof(invalid.value))!=D6_OK);
        invalid.unchanged();

        D6ReuseResult reason=-1;
        const float pos[]={1,2},vel[]={2,-4};
        Guard<D6CacheV1> refused;
        CHECK(oracle.reuse.capture(&mixed,&c,pos,vel,2,&refused.value)==D6_REUSE_UNSUPPORTED_PREPROCESSING);
        CHECK(policy.capture(session,&mixed,sizeof(mixed),&c,sizeof(c),pos,vel,2,
                             &refused.value,sizeof(refused.value),&reason)==D6_OK);
        CHECK(reason==D6_REUSE_UNSUPPORTED_PREPROCESSING);
        refused.unchanged();
        c.flags=D6_REUSE_ALLOW_MIXED;
        D6CacheV1 h1{},h2{};
        CHECK(oracle.reuse.capture(&mixed,&c,pos,vel,2,&h1)==D6_REUSE_READY);
        CHECK(policy.capture(session,&mixed,sizeof(mixed),&c,sizeof(c),pos,vel,2,&h2,sizeof(h2),&reason)==D6_OK);
        // Compare all named fields without relying on tail padding in V1 cache records.
        CHECK(reason==D6_REUSE_READY && h1.valid==1 && h2.valid==1);
        CHECK(h1.version==h2.version && h1.size==h2.size && h1.prepared==h2.prepared);
        CHECK(same(h1.context,h2.context) && same(h1.plan,h2.plan));
        CHECK(same(h1.position,h2.position) && same(h1.velocity,h2.velocity));
        CHECK(same(h1.source_position,h2.source_position) && same(h1.source_velocity,h2.source_velocity));
        CHECK(h2.source_position[0]==2 && h2.source_velocity[0]==0);
        ++c.substep;
        D6CandidateV1 a{},b{};
        CHECK(oracle.reuse.predict(&h1,&mixed,&c,&a)==D6_REUSE_READY);
        CHECK(policy.predict(session,&h2,sizeof(h2),&mixed,sizeof(mixed),&c,sizeof(c),&b,sizeof(b),&reason)==D6_OK);
        CHECK(reason==D6_REUSE_READY && a.version==b.version && a.size==b.size && a.count==b.count);
        CHECK(a.position_clamped==b.position_clamped && a.velocity_clamped==b.velocity_clamped);
        CHECK(a.basis_inverted && a.basis_inverted==b.basis_inverted && a.basis_condition==b.basis_condition);
        CHECK(a.prepared_rows_reused==b.prepared_rows_reused && a.prepared_basis_changed==b.prepared_basis_changed);
        CHECK(a.prepared_basis_condition==b.prepared_basis_condition && a.moving_basis_predicted==b.moving_basis_predicted);
        CHECK(a.substep==b.substep && same(a.position,b.position) && same(a.velocity,b.velocity));
        CHECK(b.position[0]==1 && b.velocity[1]==-4);
        c.owner+=UINT64_C(1)<<32;
        Guard<D6CandidateV1> denied;
        CHECK(oracle.reuse.predict(&h1,&mixed,&c,&denied.value)==D6_REUSE_IDENTITY_CHANGED);
        CHECK(policy.predict(session,&h2,sizeof(h2),&mixed,sizeof(mixed),&c,sizeof(c),
                             &denied.value,sizeof(denied.value),&reason)==D6_OK);
        CHECK(reason==D6_REUSE_IDENTITY_CHANGED);
        denied.unchanged();

        c.flags=D6_REUSE_SINGLE_STAGE;
        const float single=-2;
        CHECK(policy.capture(session,&p,sizeof(p),&c,sizeof(c),nullptr,&single,1,&h2,sizeof(h2),&reason)==D6_OK);
        CHECK(reason==D6_REUSE_READY && h2.source_velocity[0]==-2 && h2.source_position[0]==0);
        ++c.substep;
        auto reduced=raw;
        reduced.rows[0].min_impulse=-2;
        const auto narrow=transform(reduced,D6_PRE_LEGACY);
        CHECK(oracle.reuse.predict(&h2,&narrow,&c,&a)==D6_REUSE_READY);
        CHECK(policy.predict(session,&h2,sizeof(h2),&narrow,sizeof(narrow),&c,sizeof(c),&b,sizeof(b),&reason)==D6_OK);
        CHECK(reason==D6_REUSE_READY && b.velocity_clamped==1 && b.velocity[0]==a.velocity[0] && b.velocity[0]==-.25f);
        faults(raw,p,c,h2,D6_BUFFER_SIZE);
        CHECK(api.release(session)==D6_OK && api.close(module)==D6_OK);
        faults(raw,p,c,h2,D6X_STALE);
    }
};
}
int main(int argc,char** argv) try {
    CHECK(argc==2);
    auto* lib=dlopen(argv[1],RTLD_NOW|RTLD_LOCAL);
    CHECK(lib);
    Test test;
    test.open(argv[1],lib);
    test.exercise();
    CHECK(dlclose(lib)==0);
    std::puts("PASS policy: V1/V2 rows, four modes, coefficients, dual/single capture and prediction, rejection, size, stale");
    return 0;
} catch(const std::exception& e) {
    std::fprintf(stderr,"%s\n",e.what());
    return 1;
}
