/* Test-only dispatch table. Forward to the actual provider unless a selected
   call fails. Count at the C ABI, including any inadvertent category probes. */
#include <d6adapter/prep.h>
static D6PrepApiV1 source;
static unsigned count,at,kind;

void d6test_arm(const D6PrepApiV1* api,unsigned failAt,unsigned mode) {
    if (api) source=*api;
    count=0;
    at=failAt;
    kind=mode;
}
unsigned d6test_calls(void) { return count; }

static D6Status counted(const D6InputV1* in,uint32_t bytes,D6BatchV1* out,uint32_t size,uint32_t cap) {
    ++count;
    if (count==at && kind==1) return D6_SOURCE_REJECTED;
    D6Status rc=source.prepare(in,bytes,out,size,cap);
    if (rc==D6_OK && count==at) {
        switch (kind) {
            case 2: out->rows[0].flags|=0x8000u; break;
            case 3: out->rows[0].min_impulse=1; out->rows[0].max_impulse=-1; break;
            case 4: out->count=cap+1; break;
            case 5: out->version=0; break;
        }
    }
    return rc;
}
D6PrepareFn d6pure_query(uint32_t version) {
    if (version!=D6PREP_ABI_V1) return 0;
    /* Normal fault mode advertises only the underlying source. */
    return kind==100 ? counted : source.prepare;
}
D6Status d6prep_query(uint32_t version,uint32_t size,D6PrepApiV1* out) {
    if (!out || version!=source.version || size!=sizeof(source)) return D6_ABI_MISMATCH;
    *out=source;
    out->prepare=counted;
    return D6_OK;
}
