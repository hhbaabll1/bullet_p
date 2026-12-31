/* Test-only source selection and deterministic failure. Reuse the previous
   adapter ABI counter. The actual policy table comes from the same provider. */
#include "counted.c"
#include <d6adapter/advanced.h>
static D6PolicyQueryFn real_policy;
void probe_bind_policy(D6PolicyQueryFn fn) { real_policy=fn; }
D6Status d6policy_query(uint32_t abi,uint32_t size,D6PolicyApiV1* api) {
    return real_policy ? real_policy(abi,size,api) : D6_NOT_LOADED;
}
