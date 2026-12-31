#include <d6v/host.h>
#include <stddef.h>
_Static_assert(sizeof(D6VBodyV2)==272,"motion pose layout");
_Static_assert(offsetof(D6VBodyV2,inverse)==200,"inertia layout");
_Static_assert(offsetof(D6VHostV2,step)==16,"host prefix");
_Static_assert(sizeof(D6VTraceV2)==8+sizeof(D6HTraceV2)+544,"trace");
int main(void){return D6V_EXT_HOST==D6H_EXT_HOST;}
