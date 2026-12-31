// Test-only provider. The real provider is loaded locally, never linked as
// a dependency: lookup on this handle must not discover d6pure_query.
#include <d6adapter/advanced.h>
#include <d6p/map.h>
#include <atomic>
#include <cstdlib>
#include <dlfcn.h>
#include <type_traits>

#define TEST_ENTRY extern "C" __attribute__((visibility("default")))

namespace {
std::atomic<uint32_t> prepares{0},transforms{0};

struct Provider {
    void* handle=nullptr;
    D6PrepApiV1 prep{};
    D6PolicyApiV1 policy{};
    D6PApiV2 map{};
    D6Status status=D6_OPEN_FAILED;

    Provider() noexcept {
        const char* path=std::getenv("D6_REAL_PROVIDER");
        if (!path || !*path) return;
        handle=dlopen(path,RTLD_NOW|RTLD_LOCAL);
        if (!handle) return;
        const auto raw=reinterpret_cast<D6QueryFn>(dlsym(handle,D6PREP_ENTRY));
        const auto advanced=reinterpret_cast<D6PolicyQueryFn>(dlsym(handle,D6_POLICY_ENTRY));
        const auto project=reinterpret_cast<D6PQueryFn>(dlsym(handle,D6P_ENTRY));
        // Guard against an accidental D6_REAL_PROVIDER pointing to this proxy.
        if (!raw || !advanced || !project || dlsym(handle,"d6_counts")) {
            status=D6_ENTRY_MISSING;
            return;
        }
        try {
            status=raw(D6PREP_ABI_V1,sizeof(prep),&prep);
            if (status!=D6_OK) return;
            status=advanced(D6PREP_ABI_V1,sizeof(policy),&policy);
            if (status!=D6_OK) return;
            status=project(D6P_ABI_V2,sizeof(map),&map);
            if (status==D6_OK && !compatible()) status=D6_ABI_MISMATCH;
        } catch (...) { status=D6_INTERNAL; }
    }
    ~Provider() { if (handle) dlclose(handle); }

    bool compatible() const {
        const auto& r=policy.reuse;
        return prep.version==D6PREP_ABI_V1 && prep.size==sizeof(prep) &&
            prep.input_bytes==sizeof(D6InputV1) && prep.batch_bytes==sizeof(D6BatchV1) &&
            prep.row_bytes==sizeof(D6RowV1) && prep.scalar_bytes==sizeof(float) &&
            prep.max_rows==D6PREP_MAX_ROWS && !prep.reserved && prep.defaults && prep.prepare &&
            policy.version==D6PREP_ABI_V1 && policy.size==sizeof(policy) &&
            policy.metric_bytes==sizeof(D6MetricV1) && policy.plan_bytes==sizeof(D6PolicyPlanV1) &&
            policy.coefficient_bytes==sizeof(D6CoefficientsV1) && policy.transform && policy.coefficients &&
            r.version==D6PREP_ABI_V1 && r.size==sizeof(r) && r.context_bytes==sizeof(D6ReuseContextV1) &&
            r.cache_bytes==sizeof(D6CacheV1) && r.candidate_bytes==sizeof(D6CandidateV1) &&
            r.capture && r.predict && map.version==D6P_ABI_V2 && map.size==sizeof(map) &&
            map.plan_bytes==policy.plan_bytes && map.input_bytes==sizeof(D6PInputV2) &&
            map.result_bytes==sizeof(D6PResultV2) && map.project;
    }
};

const Provider& real() {
    static const Provider provider;
    return provider;
}

D6Status prepare(const D6InputV1* in,uint32_t ib,D6BatchV1* out,uint32_t ob,uint32_t capacity) {
    prepares.fetch_add(1,std::memory_order_relaxed);
    return real().prep.prepare(in,ib,out,ob,capacity);
}
D6Status transform(const D6BatchV1* batch,const D6MetricV1* metric,uint32_t mode,
                   uint32_t omit,uint32_t forces,D6PolicyPlanV1* out) {
    transforms.fetch_add(1,std::memory_order_relaxed);
    return real().policy.transform(batch,metric,mode,omit,forces,out);
}

template<class Table>
D6Status check(uint32_t version,uint32_t expected,uint32_t bytes,Table* out) {
    if (!out) return D6_INVALID;
    if (version!=expected) return D6_ABI_MISMATCH;
    if (bytes!=sizeof(Table)) return D6_BUFFER_SIZE;
    return real().status;
}
}

TEST_ENTRY D6Status d6prep_query(uint32_t version,uint32_t bytes,D6PrepApiV1* out) {
    const auto rc=check(version,D6PREP_ABI_V1,bytes,out);
    if (rc==D6_OK) { *out=real().prep; out->prepare=prepare; }
    return rc;
}
TEST_ENTRY D6Status d6policy_query(uint32_t version,uint32_t bytes,D6PolicyApiV1* out) {
    const auto rc=check(version,D6PREP_ABI_V1,bytes,out);
    if (rc==D6_OK) { *out=real().policy; out->transform=transform; }
    return rc;
}
TEST_ENTRY D6Status d6p_query(uint32_t version,uint32_t bytes,D6PApiV2* out) {
    const auto rc=check(version,D6P_ABI_V2,bytes,out);
    if (rc==D6_OK) *out=real().map;
    return rc;
}
TEST_ENTRY uint64_t d6_counts() {
    return (uint64_t(prepares.load(std::memory_order_relaxed))<<32) |
           transforms.load(std::memory_order_relaxed);
}

static_assert(std::is_same_v<decltype(&d6prep_query),D6QueryFn>);
static_assert(std::is_same_v<decltype(&d6policy_query),D6PolicyQueryFn>);
static_assert(std::is_same_v<decltype(&d6p_query),D6PQueryFn>);
static_assert(std::is_same_v<decltype(&prepare),D6PrepareFn>);
static_assert(std::is_same_v<decltype(&transform),D6TransformFn>);
