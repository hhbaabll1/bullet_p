/* Deliberately faulty test providers. These never overwrite the released libraries. */
#include <d6x/api.h>
#include <string.h>
#ifdef FAKE_missing
int absent_entry(void){ return 1; }
#else
static D6Status defaults(D6InputV1 *out,uint32_t n) {
    if(!out||n!=sizeof *out)return D6_INVALID;
    memset(out,0,n);out->version=D6PREP_ABI_V1;out->size=n;return D6_OK;
}
static D6Status prepare(const D6InputV1 *in,uint32_t n,D6BatchV1 *out,uint32_t size,uint32_t capacity) {
    if(!in||!out||n!=sizeof *in||size!=sizeof *out)return D6_INVALID;
    memset(out,0,size);out->version=D6PREP_ABI_V1;out->size=size;
    out->count=capacity+1; /* report an impossible count without writing beyond bounds */
    return D6_OK;
}
D6Status d6prep_query(uint32_t v,uint32_t n,D6PrepApiV1* out) {
    if(!out||n!=sizeof *out||v!=D6PREP_ABI_V1)return D6_ABI_MISMATCH;
    *out=(D6PrepApiV1){v,n,sizeof(D6InputV1),sizeof(D6BatchV1),sizeof(D6RowV1),4,D6PREP_MAX_ROWS,0,
                       D6X_REVISION,defaults,prepare};
#ifdef FAKE_mismatch
    out->scalar_bytes=8;
#endif
    return D6_OK;
}
#endif
