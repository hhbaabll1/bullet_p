#include <d6adapter/prep.h>
#include <string.h>
#if CASE == 0
int unrelated_symbol(void) { return 1; }
#else
static D6Status init(D6InputV1* x,uint32_t n) { (void)x;(void)n;return D6_INTERNAL; }
static D6Status gen(const D6InputV1* x,uint32_t n,D6BatchV1* b,uint32_t m,uint32_t cap) {
    (void)x;(void)n;(void)m;
    memset(b,0,sizeof(*b));
    b->version=D6PREP_ABI_V1;b->size=sizeof(*b);b->count=cap+1;
    return D6_OK;
}
D6Status d6prep_query(uint32_t version,uint32_t bytes,D6PrepApiV1* t) {
    if (version!=D6PREP_ABI_V1 || bytes!=sizeof(*t)) return D6_ABI_MISMATCH;
    memset(t,0,sizeof(*t));
    t->version=version; t->size=bytes; t->input_bytes=sizeof(D6InputV1);
    t->batch_bytes=sizeof(D6BatchV1); t->row_bytes=sizeof(D6RowV1);
    t->max_rows=20; t->scalar_bytes=4; t->defaults=init; t->prepare=gen;
    memcpy(t->source_revision,D6_SOURCE_REVISION,41);
    switch (CASE) {
        case 1: t->version++; break;
        case 2: t->row_bytes--; break;
        case 3: t->prepare=NULL; break;
        case 4: t->max_rows--; break;
        case 5: t->source_revision[0]='?'; break;
        case 6: t->scalar_bytes=8; break;
    }
    return D6_OK;
}
#endif
