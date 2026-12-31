#pragma once
#include <d6x/api.h>
#include <d6adapter/module.hpp>
namespace d6x { namespace impl {
D6XHandle token();
D6Status pin(D6XHandle session,d6::Session& out);
void unpin(D6XHandle session) noexcept;
D6Status hostTable(uint32_t bytes,void* out);
bool hasWorlds();
} }
