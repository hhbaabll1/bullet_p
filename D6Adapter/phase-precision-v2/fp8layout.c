#include <d6h/host.h>
#include <stddef.h>
_Static_assert(D6H_V_END==6 && D6H_BASE==0,"sample order");
_Static_assert(sizeof(D6HBodyV2)==344 && offsetof(D6HBodyV2,sample)==8,"body");
_Static_assert(offsetof(D6HTraceV2,phase)==16,"prefix");
_Static_assert(sizeof(D6HTraceV2)==16+sizeof(D6TTraceV2)+688,"trace");
_Static_assert(offsetof(D6HHostV2,step)==16,"table");
int main(void){return D6H_EXT_HOST==D6T_EXT_HOST;}
