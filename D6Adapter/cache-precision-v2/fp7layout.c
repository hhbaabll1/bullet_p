#include <d6w/host.h>
#include <stddef.h>
_Static_assert(offsetof(D6WTraceV2,condition)==80,"trace");
_Static_assert(offsetof(D6WTraceV2,active)==96,"totals");
_Static_assert(offsetof(D6WReplayV2,dt)==16,"dt");
_Static_assert(sizeof(((D6WTraceV2*)0)->seed)==40*sizeof(double),"phase seeds");
int main(void){return D6W_ABI_V2!=D6X_ABI_V2;}
