/* V1-only test provider. Load the real implementation locally, without a
   DT_NEEDED dependency that would also expose its optional query symbols. */
#include <d6adapter/prep.h>
#include <dlfcn.h>
#include <stdlib.h>

static void* real_library;
static D6QueryFn real_query;

__attribute__((constructor)) static void init_legacy(void) {
    const char* path=getenv("D6X_LEGACY_REAL");
    if (!path || *path!='/') return;
    real_library=dlopen(path,RTLD_NOW|RTLD_LOCAL);
    if (real_library) real_query=(D6QueryFn)dlsym(real_library,D6PREP_ENTRY);
}

__attribute__((destructor)) static void stop_legacy(void) {
    real_query=NULL;
    if (real_library) dlclose(real_library);
    real_library=NULL;
}

__attribute__((visibility("default")))
D6Status d6prep_query(uint32_t version,uint32_t bytes,D6PrepApiV1* out) {
    if (!real_query) return D6_ENTRY_MISSING;
    return real_query(version,bytes,out);
}
