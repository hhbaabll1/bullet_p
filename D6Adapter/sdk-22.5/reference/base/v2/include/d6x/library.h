#ifndef D6X_LIBRARY_H
#define D6X_LIBRARY_H
/* Optional caller-side POSIX loader. Initialize to {0}, do not copy, serialize
   open/close against calls. No address from this struct survives close. */
#include "api.h"
#include <dlfcn.h>
#include <string.h>
typedef struct { void* mapping; D6XApiV2 api; } D6XLibrary;
static inline D6Status d6x_library_open(D6XLibrary* lib,const char* path) {
    if(!lib||!path||path[0]!='/')return D6_INVALID;
    if(lib->mapping)return D6_BUSY;
    void* dl=dlopen(path,RTLD_NOW|RTLD_LOCAL);
    if(!dl)return D6_OPEN_FAILED;
    D6XQueryFn query=(D6XQueryFn)dlsym(dl,D6X_ENTRY);
    D6XApiV2 a;
    memset(&a,0,sizeof a);
    D6Status rc=query?query(D6X_ABI_V2,sizeof a,&a):(D6Status)D6_ENTRY_MISSING;
    if(rc==D6_OK && (a.version!=D6X_ABI_V2 || a.size!=sizeof a || a.provider_abi!=D6PREP_ABI_V1 ||
       a.host_scalar_bytes || a.source_scalar_bytes!=4 || a.handle_bytes!=sizeof(D6XHandle) ||
       a.max_rows!=D6PREP_MAX_ROWS || a.input_bytes!=sizeof(D6InputV1) || a.batch_bytes!=sizeof(D6BatchV1) ||
       a.row_bytes!=sizeof(D6RowV1) || a.request_bytes!=sizeof(D6XRequestV2) ||
       a.capability_bytes!=sizeof(D6XCapabilitiesV2) || !a.open || !a.close || !a.acquire ||
       !a.release || !a.extension || !a.capabilities || !a.defaults || !a.prepare ||
       !a.convert || !a.message || !a.can_unload))rc=D6_ABI_MISMATCH;
    if(rc!=D6_OK){dlclose(dl);return rc;}
    lib->mapping=dl;lib->api=a;return D6_OK;
}
static inline D6Status d6x_library_close(D6XLibrary* lib) {
    if(!lib)return D6_INVALID;
    if(!lib->mapping)return D6_NOT_LOADED;
    D6Status rc=lib->api.can_unload();
    if(rc!=D6_OK)return rc;
    if(dlclose(lib->mapping))return D6_CLOSE_FAILED;
    memset(lib,0,sizeof *lib);
    return D6_OK;
}
#endif
