#include <d6j/host.h>
#include <stddef.h>
_Static_assert(offsetof(D6JInputV2,previous)==24,"input");
_Static_assert(sizeof(D6JInfoV2)==32,"info");
_Static_assert(offsetof(D6JSampleV2,input)==32,"sample");
_Static_assert(offsetof(D6JResultV2,begin)==16,"result");
_Static_assert(offsetof(D6JHostV2,create)==32,"ABI");
int main(void){
    D6JInputV2 v={0};
    v.policy=D6J_HOST64;
    return v.policy!=3 || D6J_MAX_TRACE!=4096;
}
