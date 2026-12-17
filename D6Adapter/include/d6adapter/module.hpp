#pragma once
#include "advanced.h"
#include <memory>
#include <mutex>

namespace d6 {
struct Provider;
enum : D6Status { D6_NO_JOINT=13, D6_DUPLICATE_ID=14, D6_HOST_REJECTED=15, D6_NO_SAMPLE=16 };

// Each session pins the loaded provider. Copies independently retain the mapping.
// Do not mutate a session concurrently with calls through the same session.
class Session {
    std::shared_ptr<const Provider> provider_;
    friend class Module;
    friend struct ProviderAccess;
    bool advanced_=false;
public:
    bool repeatableRows() const noexcept;
    bool ready() const noexcept { return bool(provider_); }
    void reset() noexcept { provider_.reset(); advanced_=false; }
    // Borrowed optional extension, valid while this session pins the module.
    const D6PolicyApiV1* policy() const noexcept;
    D6Status defaults(D6InputV1&) const noexcept;
    D6Status prepare(const D6InputV1&,D6BatchV1&,uint32_t capacity=D6PREP_MAX_ROWS) const noexcept;
};

// One active provider per module. Explicit close refuses outstanding sessions.
// Destruction relinquishes the owner, the last surviving session defers unload.
class Module {
    mutable std::mutex mutex_;
    std::shared_ptr<Provider> provider_;
public:
    Module()=default;
    Module(const Module&)=delete;
    Module& operator=(const Module&)=delete;
    D6Status open(const char* absolute_path);
    D6Status acquire(Session&) const;
    D6Status acquireAdvanced(Session&) const;
    D6Status close();
    bool loaded() const;
};
const char* statusMessage(D6Status) noexcept;
}
