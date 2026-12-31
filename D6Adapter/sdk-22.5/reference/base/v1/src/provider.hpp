#include <d6p/map.h>
#pragma once
#include "d6adapter/module.hpp"
namespace d6 {
// Only private scratch may be overwritten when a provider fails. Each public
// API publishes exactly once after checking the header, rows and capacity.
struct ProviderAccess {
    static void raw(Session& s){s.advanced_=false;}
    static D6PApiV2 projection(const Session&) noexcept;
    static D6Status write(const Session&,const D6InputV1&,D6BatchV1&,uint32_t) noexcept;
};
}
