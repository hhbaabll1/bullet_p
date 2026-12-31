#ifdef D6X_WITH_HOST
#include <d6l/host.h>
#endif
#include <d6t/host.h>
#include <d6c/host.h>
#include <d6r/host.h>
#include <d6k/host.h>
#include <d6p/host.h>
#include "provider.hpp"
#include <d6b/host.h>
#include "internal.hpp"
#include "numeric.hpp"
#include <d6n/host.h>
#include <d6e/host.h>
#include <d6z/host.h>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <sys/random.h>
#include <unordered_map>
#include <vector>
#include <type_traits>

static_assert(sizeof(float)==4 && sizeof(double)==8 && sizeof(D6XHandle)==8);
static_assert(sizeof(D6XRequestV2)==32 && sizeof(D6XCapabilitiesV2)==88);
static_assert(std::is_standard_layout<D6XApiV2>::value && sizeof(void*)==8);
namespace d6x { namespace impl {
namespace {
#ifdef D6X_WITH_HOST
constexpr uint32_t width=D6_HOST_BYTES;
#else
constexpr uint32_t width=0;
#endif
// Process-local identifiers. Never dereference an input handle. Distinct
// domains separate the standalone DSO and the two matching host bindings.
uint64_t epoch() {
    uint64_t n;
    ssize_t got;
    do { got=getrandom(&n,sizeof(n),0); } while(got<0 && errno==EINTR);
    if(got!=ssize_t(sizeof(n))) throw std::runtime_error("no handle epoch");
    return n;
}
struct SessionEntry {
    d6::Session session;
    uint64_t borrowed=0;
};
struct Registry {
    std::mutex mutex;
    std::unordered_map<uint64_t,std::unique_ptr<d6::Module>> modules;
    std::unordered_map<uint64_t,SessionEntry> sessions;
};
Registry& registry() { static Registry r;return r; }
template<class F> D6Status guard(F&& f) noexcept {
    try { return f(); } catch(...) {return D6_INTERNAL;}
}
}
D6XHandle token() {
    static std::atomic<uint64_t> serial{epoch() & ((UINT64_C(1)<<59)-1)};
    const auto n=serial.fetch_add(1,std::memory_order_relaxed)+1;
    if(n>=(UINT64_C(1)<<60)) throw std::overflow_error("token space exhausted");
    return (uint64_t(width+1)<<60)|n;
}
D6Status pin(D6XHandle handle,d6::Session& out) {
    auto& reg=registry();
    std::lock_guard<std::mutex> lock(reg.mutex);
    auto it=reg.sessions.find(handle);
    if(it==reg.sessions.end()) return D6X_STALE;
    if(out.ready()) return D6_BUSY;
    out=it->second.session;
    ++it->second.borrowed;
    return D6_OK;
}
void unpin(D6XHandle h) noexcept {
    auto& reg=registry();
    std::lock_guard<std::mutex> lock(reg.mutex);
    auto it=reg.sessions.find(h);
    if(it!=reg.sessions.end() && it->second.borrowed) --it->second.borrowed;
}
namespace {
template<class F> D6Status use(D6XHandle h,F&& f) noexcept {
    return guard([&]() -> D6Status {
        struct Hold {
            D6XHandle h;
            d6::Session s;
            ~Hold(){ if(s.ready()) { s.reset(); unpin(h); } }
        } hold{h,{}};
        const auto rc=pin(h,hold.s);
        if(rc!=D6_OK) return rc;
        return f(hold.s);
    });
}
template<class F> D6Status advanced(D6XHandle h,F&& f) noexcept {
    return use(h,[&](const d6::Session& s)->D6Status{
        return s.policy()?f(*s.policy()):D6Status(D6_UNSUPPORTED);
    });
}
D6Status openModule(const char* path,uint32_t length,D6XHandle* out) noexcept {
    if(!out||!path||!length||length>=4096||path[0]!='/'||std::memchr(path,0,length))return D6_INVALID;
    return guard([&]()->D6Status{
        auto m=std::make_unique<d6::Module>();
        auto rc=m->open(std::string(path,length).c_str());
        if(rc!=D6_OK)return rc;
        auto& r=registry();
        std::lock_guard<std::mutex> lock(r.mutex);
        auto id=token();
        r.modules.emplace(id,std::move(m));*out=id;return D6_OK;
    });
}
D6Status closeModule(D6XHandle h) noexcept {
    return guard([&]()->D6Status{
        auto& r=registry();
        std::lock_guard<std::mutex> lock(r.mutex);
        auto m=r.modules.find(h);
        if(m==r.modules.end())return D6X_STALE;
        auto rc=m->second->close();
        if(rc==D6_OK)r.modules.erase(m);
        return rc;
    });
}
D6Status acquire(D6XHandle h,uint32_t flags,D6XHandle* out) noexcept {
    if(!out||(flags&~uint32_t(D6X_ADVANCED)))return D6_INVALID;
    return guard([&]()->D6Status{
        auto& r=registry();
        std::lock_guard<std::mutex> lock(r.mutex);
        auto it=r.modules.find(h);
        if(it==r.modules.end())return D6X_STALE;
        SessionEntry e;
        const auto rc=flags?it->second->acquireAdvanced(e.session):it->second->acquire(e.session);
        if(rc!=D6_OK)return rc;
        const auto id=token();
        r.sessions.emplace(id,std::move(e));*out=id;return D6_OK;
    });
}
D6Status release(D6XHandle h) noexcept {
    return guard([&]()->D6Status{
        auto& r=registry();
        std::lock_guard<std::mutex> lock(r.mutex);
        auto it=r.sessions.find(h);
        if(it==r.sessions.end())return D6X_STALE;
        if(it->second.borrowed)return D6_BUSY;
        r.sessions.erase(it);return D6_OK;
    });
}
D6Status canUnload() noexcept {
    return guard([]()->D6Status{
#ifdef D6X_WITH_HOST
        if(hasWorlds())return D6_BUSY;
#endif
        auto& r=registry();
        std::lock_guard<std::mutex> lock(r.mutex);
        return r.modules.empty()&&r.sessions.empty()?D6_OK:D6_BUSY;
    });
}
D6Status describe(D6XHandle h,const D6XRequestV2* q,uint32_t n,D6XCapabilitiesV2* out,uint32_t z) noexcept {
    if(!q||!out)return D6_INVALID;
    if(n!=sizeof(*q)||z!=sizeof(*out)||q->size!=n)return D6_BUFFER_SIZE;
    if(q->version!=D6X_ABI_V2 || width!=q->host_scalar_bytes)return D6_ABI_MISMATCH;
    if(q->route>D6X_ROUTE_ORIGINAL || q->reserved[0]||q->reserved[1] || q->required&~UINT64_C(65535))return D6_INVALID;
    return use(h,[&](const d6::Session& s)->D6Status {
        const bool host=q->route!=D6X_ROUTE_RAW;
        if(q->route==D6X_ROUTE_ORIGINAL || (host&&!width))return D6_UNSUPPORTED;
        D6XCapabilitiesV2 c{};
        c.version=D6X_ABI_V2;c.size=sizeof(c);c.route=q->route;
        c.host_scalar_bytes=width;c.source_scalar_bytes=4;c.max_rows=D6PREP_MAX_ROWS;
        std::memcpy(c.revision,D6X_REVISION,sizeof(c.revision));
        c.advanced=bool(s.policy());
        c.available=D6X_RAW;
        if(s.repeatableRows())c.available|=D6X_REPEATABLE;
        if(c.advanced)c.available|=D6X_POLICY|D6X_PREDICT;
        if(host){
            c.backend=(q->route==D6X_ROUTE_1||q->route==D6X_ROUTE_3A)?D6X_PGS:D6X_TGS;
            c.available|=D6X_HOST|D6X_FEEDBACK;
            if(c.advanced && c.backend==D6X_PGS)c.available|=D6X_SNAPSHOT;
            if(c.advanced && q->route==D6X_ROUTE_1)c.available|=D6X_SI_WARM;
        }
        if(q->required&~c.available)return D6_UNSUPPORTED;
        *out=c;return D6_OK;
    });
}
template<class T> D6Status v1(const T& x) {
    if(x.version!=D6PREP_ABI_V1)return D6_ABI_MISMATCH;
    return x.size==sizeof(x)?D6_OK:D6_BUFFER_SIZE;
}
D6Status rowCheck(const D6RowV1& r) {
    auto vec=[](D6Vec3 a){return std::isfinite(a.x)&&std::isfinite(a.y)&&std::isfinite(a.z);};
    if(!vec(r.linear0)||!vec(r.angular0)||!vec(r.linear1)||!vec(r.angular1)||
       !std::isfinite(r.geometric_error)||!std::isfinite(r.velocity_target)||
       !std::isfinite(r.min_impulse)||!std::isfinite(r.max_impulse)||r.min_impulse>r.max_impulse||
       ((r.flags&(D6_SPRING|D6_RESTITUTION))&&(!std::isfinite(r.mod0)||!std::isfinite(r.mod1)||r.mod0<0||r.mod1<0))||
       ((r.flags&D6_RESTITUTION)&&r.mod0>1)) return D6_INVALID;
    if(r.flags&~127u || r.axis< -1||r.axis>5||r.kind>D6_ROW_DISTANCE ||
       ((r.flags&D6_SPRING)&&(r.flags&D6_RESTITUTION))||
       ((r.flags&D6_ACCELERATION)&&!(r.flags&D6_SPRING)))return D6_UNSUPPORTED;
    switch(r.solve_hint){
      case 0:case 256:case 258:case 512:case 768:case 2048:case 2049:return D6_OK;
      default:return D6_UNSUPPORTED;
    }
}
D6Status batchCheck(const D6BatchV1& b) {
    if(auto rc=v1(b))return rc;
    if(b.count>D6PREP_MAX_ROWS)return D6_CAPACITY;
    if((b.locked|b.limited)&~63u || (b.locked&b.limited) || b.driving&~255u)return D6_UNSUPPORTED;
    for(auto a:{b.anchor[0],b.anchor[1],b.body0_world_offset})
        if(!std::isfinite(a.x)||!std::isfinite(a.y)||!std::isfinite(a.z))return D6_INVALID;
    const auto& s=b.mass_scale;
    for(auto v:{s.linear0,s.angular0,s.linear1,s.angular1})if(!std::isfinite(v)||v<0)return D6_INVALID;
    for(uint32_t i=0;i<b.count;i++)if(auto rc=rowCheck(b.rows[i]))return rc;
    return D6_OK;
}
D6Status defaults(D6XHandle h,D6InputV1* out,uint32_t bytes) noexcept {
    if(!out)return D6_INVALID;
    if(bytes!=sizeof(*out))return D6_BUFFER_SIZE;
    return use(h,[&](const d6::Session& s){return s.defaults(*out);});
}
D6Status prepare(D6XHandle h,const D6InputV1* x,uint32_t n,D6BatchV1* out,uint32_t z,uint32_t cap) noexcept {
    if(!x||!out)return D6_INVALID;
    if(n!=sizeof(*x)||z!=sizeof(*out))return D6_BUFFER_SIZE;
    if(auto rc=v1(*x))return rc;
    if(cap>D6PREP_MAX_ROWS)return D6_CAPACITY;
    return use(h,[&](const d6::Session& s)->D6Status {
        D6BatchV1 b;
        // Same checked provider as Session::prepare, one private staging buffer.
        if(auto rc=d6::ProviderAccess::write(s,*x,b,cap))return rc;
        if(auto rc=batchCheck(b))return rc;
        *out=b;return D6_OK;
    });
}
D6Status transform(D6XHandle h,const D6BatchV1* b,uint32_t nb,const D6MetricV1* m,uint32_t nm,
                   uint32_t mode,uint32_t omit,uint32_t force,D6PolicyPlanV1* out,uint32_t size) noexcept {
    if(!b||!m||!out)return D6_INVALID;
    if(nb!=sizeof(*b)||nm!=sizeof(*m)||size!=sizeof(*out))return D6_BUFFER_SIZE;
    if(mode>D6_PRE_IMPROVED_SLERP||omit>1||force>1)return D6_INVALID;
    if(auto rc=batchCheck(*b))return rc;
    return advanced(h,[&](const D6PolicyApiV1& p)->D6Status{
        D6PolicyPlanV1 a{};
        if(auto rc=p.transform(b,m,mode,omit,force,&a))return rc;
        if(auto rc=v1(a))return rc;
        if(auto rc=batchCheck(a.source))return rc;
        if(auto rc=batchCheck(a.active))return rc;
        if(a.source.count!=b->count || a.active.count>b->count || a.mode!=mode)return D6_INVALID;
        *out=a;return D6_OK;
    });
}
D6Status coefficients(D6XHandle h,const D6RowV1* r,uint32_t nb,float dt,float response,float speed,
                      uint32_t small,D6CoefficientsV1* out,uint32_t n) noexcept {
    if(!r||!out||small>1)return D6_INVALID;
    if(nb!=sizeof(*r)||n!=sizeof(*out))return D6_BUFFER_SIZE;
    if(auto rc=rowCheck(*r))return rc;
    return advanced(h,[&](const D6PolicyApiV1& p)->D6Status{
        D6CoefficientsV1 a{};
        if(auto rc=p.coefficients(r,dt,response,speed,small,&a))return rc;
        for(auto v:{a.constant,a.unbiased,a.inverse_diagonal,a.cfm})if(!std::isfinite(v))return D6_INVALID;
        *out=a;return D6_OK;
    });
}
D6Status policyInput(const D6PolicyPlanV1& p,const D6ReuseContextV1& ctx) {
    if(auto rc=v1(p))return rc;
    if(auto rc=v1(ctx))return rc;
    if(ctx.flags&~((1u<<17)-1))return D6_INVALID;
    if(auto rc=batchCheck(p.source))return rc;
    return batchCheck(p.active);
}
D6Status capture(D6XHandle h,const D6PolicyPlanV1* plan,uint32_t n,const D6ReuseContextV1* ctx,uint32_t m,
                 const float* x,const float* v,uint32_t count,D6CacheV1* out,uint32_t z,D6ReuseResult* why) noexcept {
    if(!plan||!ctx||!out||!why)return D6_INVALID;
    if(n!=sizeof(*plan)||m!=sizeof(*ctx)||z!=sizeof(*out))return D6_BUFFER_SIZE;
    if(count>D6PREP_MAX_ROWS||count!=plan->active.count)return D6_CAPACITY;
    if(count&&(!v||(!x&&!(ctx->flags&D6_REUSE_SINGLE_STAGE))))return D6_INVALID;
    if(auto rc=policyInput(*plan,*ctx))return rc;
    return advanced(h,[&](const D6PolicyApiV1& p)->D6Status{
        D6CacheV1 cache{};
        auto reason=p.reuse.capture(plan,ctx,x,v,count,&cache);
        if(reason<0||reason>D6_REUSE_PREPARED_LAYOUT_CHANGED)return D6_INTERNAL;
        if(reason==D6_REUSE_READY){
            if(v1(cache)||!cache.valid||cache.plan.active.count!=count)return D6_ABI_MISMATCH;
            *out=cache;
        }
        *why=reason;return D6_OK;
    });
}
D6Status predict(D6XHandle h,const D6CacheV1* cache,uint32_t z,const D6PolicyPlanV1* plan,uint32_t n,
                 const D6ReuseContextV1* ctx,uint32_t m,D6CandidateV1* out,uint32_t size,D6ReuseResult* why) noexcept {
    if(!plan||!ctx||!cache||!out||!why)return D6_INVALID;
    if(n!=sizeof(*plan)||m!=sizeof(*ctx)||z!=sizeof(*cache)||size!=sizeof(*out))return D6_BUFFER_SIZE;
    if(auto rc=policyInput(*plan,*ctx))return rc;
    if(cache->valid){
        if(auto rc=v1(*cache))return rc;
        if(auto rc=policyInput(cache->plan,cache->context))return rc;
    }
    return advanced(h,[&](const D6PolicyApiV1& p)->D6Status{
        D6CandidateV1 candidate{};
        auto reason=p.reuse.predict(cache,plan,ctx,&candidate);
        if(reason<0||reason>D6_REUSE_PREPARED_LAYOUT_CHANGED)return D6_INTERNAL;
        if(reason==D6_REUSE_READY){
            if(v1(candidate)||candidate.count!=plan->active.count)return D6_ABI_MISMATCH;
            *out=candidate;
        }
        *why=reason;return D6_OK;
    });
}
D6Status extension(D6XHandle h,uint32_t id,uint32_t v,uint32_t n,void* out) noexcept {
    if(!out)return D6_INVALID;
    if(v!=D6X_ABI_V2)return D6_ABI_MISMATCH;
    return use(h,[&](const d6::Session& s)->D6Status{
        if(id==D6X_EXT_POLICY){
            if(!s.policy())return D6_UNSUPPORTED;
            if(n!=sizeof(D6XPolicyV2))return D6_BUFFER_SIZE;
            D6XPolicyV2 a{v,n,sizeof(D6MetricV1),sizeof(D6PolicyPlanV1),sizeof(D6CoefficientsV1),
                         sizeof(D6ReuseContextV1),sizeof(D6CacheV1),sizeof(D6CandidateV1),
                         transform,coefficients,capture,predict};
            std::memcpy(out,&a,n);return D6_OK;
        }
#ifdef D6X_WITH_HOST
        if(id==D6Z_EXT_HOST)return zTable(n,out);
        if(id==D6V_EXT_HOST)return vTable(n,out);
        if(id==D6H_EXT_HOST)return hTable(n,out);
        if(id==D6W_EXT_HOST)return wTable(n,out);
        if(id==D6J_EXT_HOST)return jTable(n,out);
        if(id==D6E_EXT_HOST)return effectiveTable(n,out);
        if(id==D6N_EXT_HOST)return numericTable(n,out);
        if(id==D6B_EXT_HOST)return buildTable(n,out);
        if(id==D6T_EXT_HOST){
            if(!d6::ProviderAccess::projection(s).project)return D6_UNSUPPORTED;
            return phaseTable(n,out);
        }
        if(id==D6L_EXT_HOST)return d6l_query(D6L_ABI_V2,n,static_cast<D6LHostV2*>(out));
        if(id==D6C_EXT_HOST){
            if(!d6::ProviderAccess::projection(s).project)return D6_UNSUPPORTED;
            return historyTable(n,out);
        }
        if(id==D6R_EXT_HOST){
            if(!d6::ProviderAccess::projection(s).project)return D6_UNSUPPORTED;
            return rowTable(n,out);
        }
        if(id==D6K_EXT_HOST){
            if(!d6::ProviderAccess::projection(s).project)return D6_UNSUPPORTED;
            return backendTable(n,out);
        }
        if(id==D6P_EXT_HOST){
            if(!d6::ProviderAccess::projection(s).project)return D6_UNSUPPORTED;
            return mapTable(n,out);
        }
        if(id==D6X_EXT_HOST)return hostTable(n,out);
#endif
        return D6_UNSUPPORTED;
    });
}
D6Status convert(const double* src,uint32_t count,float* out,uint32_t capacity) noexcept {
    if(count>capacity)return D6_CAPACITY;
    if(!count)return D6_OK;
    if(!src||!out)return D6_INVALID;
    if(!d6n::environment())return D6_UNSUPPORTED;
    // Atomic validation without allocating an unbounded temporary.
    for(uint32_t i=0;i<count;++i) {
        if(!d6n::fitsSource(src[i]))return D6X_RANGE;
    }
    for(uint32_t i=0;i<count;++i)out[i]=static_cast<float>(src[i]); // preflighted
    return D6_OK;
}
D6Status message(D6Status code,char* out,uint32_t n) noexcept {
    if(!out)return D6_INVALID;
    auto msg=code==D6X_STALE?"invalid or expired handle":code==D6X_RANGE?"outside FP32 range":d6::statusMessage(code);
    auto size=std::strlen(msg)+1;
    if(size>n)return D6_BUFFER_SIZE;
    std::memcpy(out,msg,size);return D6_OK;
}
} // namespace
D6Status query(uint32_t v,uint32_t n,D6XApiV2* out) noexcept {
    if(!out)return D6_INVALID;
    if(v!=D6X_ABI_V2)return D6_ABI_MISMATCH;
    if(n!=sizeof(*out))return D6_BUFFER_SIZE;
    *out={v,n,D6PREP_ABI_V1,sizeof(D6XHandle),sizeof(D6InputV1),sizeof(D6BatchV1),sizeof(D6RowV1),
          sizeof(D6XRequestV2),sizeof(D6XCapabilitiesV2),width,4,D6PREP_MAX_ROWS,
          openModule,closeModule,acquire,release,describe,extension,defaults,prepare,convert,message,canUnload};
    return D6_OK;
}
} }
#ifdef D6X_WITH_HOST
extern "C" D6Status d6x_host_query(uint32_t v,uint32_t n,D6XApiV2* out){
#else
extern "C" __attribute__((visibility("default"))) D6Status d6x_query(uint32_t v,uint32_t n,D6XApiV2* out){
#endif
    return d6x::impl::query(v,n,out);
}
