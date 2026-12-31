#pragma once
#include <d6x/api.h>
#include <d6adapter/module.hpp>
namespace d6x { namespace impl {
D6XHandle token();
D6Status pin(D6XHandle session,d6::Session& out);
void unpin(D6XHandle session) noexcept;
D6Status zTable(uint32_t,void*);
D6Status vTable(uint32_t,void*);
D6Status hTable(uint32_t,void*);
D6Status wTable(uint32_t,void*);
D6Status jTable(uint32_t,void*);
D6Status effectiveTable(uint32_t,void*);
D6Status numericTable(uint32_t,void*);
D6Status hostTable(uint32_t bytes,void* out);
bool hasWorlds();
D6Status phaseTable(uint32_t,void*);
D6Status historyTable(uint32_t,void*);
D6Status rowTable(uint32_t,void*);
D6Status backendTable(uint32_t,void*);
D6Status mapTable(uint32_t,void*);
D6Status buildTable(uint32_t,void*);
} }
