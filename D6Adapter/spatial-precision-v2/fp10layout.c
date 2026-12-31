#include <d6z/host.h>
#include <stddef.h>
_Static_assert(offsetof(D6ZHostV2,step)==16,"host prefix");
_Static_assert(offsetof(D6ZInfoV2,completed)==32,"ordinal layout");
_Static_assert(offsetof(D6ZInfoV2,error)==112,"body offsets");
_Static_assert(sizeof(D6ZInfoV2)==112+8*D6PREP_MAX_ROWS,"trace ABI");
int main(void){return D6Z_EXT_HOST==D6V_EXT_HOST;}
