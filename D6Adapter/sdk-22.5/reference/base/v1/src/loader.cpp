#include "provider.hpp"
#include <dlfcn.h>
#include <cstring>
#include <utility>

namespace d6 {
struct Provider {
    void* handle=nullptr;
    bool repeatable=false;
    D6PrepApiV1 api={};
    D6PolicyApiV1 policy={};
    ~Provider() { if (handle) dlclose(handle); }
};
D6PApiV2 ProviderAccess::projection(const Session& s) noexcept try {
    if(!s.policy())return {};
    auto fn=reinterpret_cast<D6PQueryFn>(dlsym(s.provider_->handle,D6P_ENTRY));
    D6PApiV2 a{};
    if(!fn || fn(D6P_ABI_V2,sizeof a,&a)!=D6_OK || a.version!=D6P_ABI_V2 ||
       a.size!=sizeof a || a.plan_bytes!=sizeof(D6PolicyPlanV1) ||
       a.input_bytes!=sizeof(D6PInputV2) || a.result_bytes!=sizeof(D6PResultV2))return {};
    return a;
} catch(...) {return {};}
const char* statusMessage(D6Status s) noexcept {
    switch(s) {
        case D6_OK:return "success";
        case D6_INVALID:return "invalid input";
        case D6_ABI_MISMATCH:return "provider ABI, layout or revision mismatch";
        case D6_BUFFER_SIZE:return "buffer size mismatch";
        case D6_CAPACITY:return "row capacity exceeded";
        case D6_SOURCE_REJECTED:return "external prepareD6Drive rejected the input";
        case D6_NOT_LOADED:return "no provider";
        case D6_BUSY:return "module, joint or simulation is busy";
        case D6_OPEN_FAILED:return "cannot load provider";
        case D6_ENTRY_MISSING:return "d6prep_query missing";
        case D6_CLOSE_FAILED:return "dlclose failed";
        case D6_UNSUPPORTED:return "unsupported semantics";
        case D6_NO_JOINT:return "joint is not registered";
        case D6_DUPLICATE_ID:return "custom constraint ID is already in use";
        case D6_HOST_REJECTED:return "host rejected the operation";
        case D6_NO_SAMPLE:return "no prepared batch for the current revision";
        default:return "internal error";
    }
}
D6Status Module::open(const char* path) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (provider_) return D6_BUSY;
    if (!path || path[0]!='/') return D6_INVALID;
    auto candidate=std::make_shared<Provider>();
    candidate->handle=dlopen(path,RTLD_NOW|RTLD_LOCAL);
    if (!candidate->handle) return D6_OPEN_FAILED;
    const auto query=reinterpret_cast<D6QueryFn>(dlsym(candidate->handle,D6PREP_ENTRY));
    if (!query) return D6_ENTRY_MISSING;
    auto& api=candidate->api;
    try {
        const auto status=query(D6PREP_ABI_V1,sizeof(api),&api);
        if (status!=D6_OK) return status;
    } catch (...) { return D6_INTERNAL; }
    if (api.version!=D6PREP_ABI_V1 || api.size!=sizeof(api) ||
        api.input_bytes!=sizeof(D6InputV1) || api.batch_bytes!=sizeof(D6BatchV1) ||
        api.row_bytes!=sizeof(D6RowV1) || api.scalar_bytes!=sizeof(float) ||
        api.max_rows!=D6PREP_MAX_ROWS || api.reserved || !api.defaults || !api.prepare ||
        std::memcmp(api.source_revision,D6_SOURCE_REVISION,sizeof(api.source_revision)))
        return D6_ABI_MISMATCH;
    const auto pure=reinterpret_cast<D6PureQueryFn>(dlsym(candidate->handle,D6PURE_ENTRY));
    // Legacy and decorated providers are always called. They can be stateful
    // or fault-injecting even when their revision and ABI match this one.
    if (pure) {
        try { candidate->repeatable=pure(D6PREP_ABI_V1)==api.prepare; }
        catch (...) { return D6_INTERNAL; }
    }
    // Optional symbol keeps the raw V1 provider and old consumers compatible.
    auto extension=reinterpret_cast<D6PolicyQueryFn>(dlsym(candidate->handle,D6_POLICY_ENTRY));
    if (extension) {
        auto& p=candidate->policy;
        try {
            if (extension(D6PREP_ABI_V1,sizeof(p),&p)!=D6_OK) return D6_ABI_MISMATCH;
        } catch (...) { return D6_INTERNAL; }
        const auto& r=p.reuse;
        if (p.version!=D6PREP_ABI_V1 || p.size!=sizeof(p) ||
            p.metric_bytes!=sizeof(D6MetricV1) || p.plan_bytes!=sizeof(D6PolicyPlanV1) ||
            p.coefficient_bytes!=sizeof(D6CoefficientsV1) || !p.transform || !p.coefficients ||
            r.version!=D6PREP_ABI_V1 || r.size!=sizeof(r) ||
            r.context_bytes!=sizeof(D6ReuseContextV1) || r.cache_bytes!=sizeof(D6CacheV1) ||
            r.candidate_bytes!=sizeof(D6CandidateV1) || !r.capture || !r.predict)
            return D6_ABI_MISMATCH;
    }
    provider_=std::move(candidate);
    return D6_OK;
}
bool Module::loaded() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return bool(provider_);
}
D6Status Module::acquire(Session& session) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (session.ready()) return D6_BUSY;
    if (!provider_) return D6_NOT_LOADED;
    session.advanced_=false;
    session.provider_=provider_;
    return D6_OK;
}
D6Status Module::acquireAdvanced(Session& session) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (session.ready()) return D6_BUSY;
    if (!provider_) return D6_NOT_LOADED;
    if (!provider_->policy.transform) return D6_UNSUPPORTED;
    session.provider_=provider_;
    session.advanced_=true;
    return D6_OK;
}
const D6PolicyApiV1* Session::policy() const noexcept {
    return advanced_ && provider_?&provider_->policy:nullptr;
}
D6Status Module::close() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!provider_) return D6_NOT_LOADED;
    if (provider_.use_count()!=1) return D6_BUSY;
    if (dlclose(provider_->handle)!=0) return D6_CLOSE_FAILED;
    provider_->handle=nullptr;
    provider_.reset();
    return D6_OK;
}
D6Status Session::defaults(D6InputV1& input) const noexcept {
    if (!provider_) return D6_NOT_LOADED;
    try {
        D6InputV1 value={};
        const D6Status rc=provider_->api.defaults(&value,sizeof(value));
        if (rc!=D6_OK) return rc;
        if (value.version!=D6PREP_ABI_V1 || value.size!=sizeof(value)) return D6_ABI_MISMATCH;
        input=value;
        return D6_OK;
    }
    catch (...) { return D6_INTERNAL; }
}
bool Session::repeatableRows() const noexcept {
    return provider_ && provider_->repeatable;
}
D6Status ProviderAccess::write(const Session& s,const D6InputV1& in,D6BatchV1& batch,uint32_t cap) noexcept {
    if (!s.provider_) return D6_NOT_LOADED;
    if (cap>D6PREP_MAX_ROWS) return D6_CAPACITY;
    try {
        if (!s.provider_->repeatable) batch={};
        const auto rc=s.provider_->api.prepare(&in,sizeof(in),&batch,sizeof(batch),cap);
        if (rc!=D6_OK) return rc;
        if (batch.version!=D6PREP_ABI_V1 || batch.size!=sizeof(batch)) return D6_ABI_MISMATCH;
        if (batch.count>cap) return D6_CAPACITY;
        return D6_OK;
    } catch (...) { return D6_INTERNAL; }
}
D6Status Session::prepare(const D6InputV1& in,D6BatchV1& result,uint32_t cap) const noexcept {
    D6BatchV1 batch;
    const auto rc=ProviderAccess::write(*this,in,batch,cap);
    if (rc==D6_OK) result=batch;
    return rc;
}
}
