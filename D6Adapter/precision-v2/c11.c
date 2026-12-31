#include <d6n/host.h>
#include <stdio.h>
_Static_assert(sizeof(((D6NJointV2*)0)->desc.axis[0].drive.stiffness)==8,"wide");
_Static_assert(sizeof(((D6XJointV2*)0)->desc.axis[0].drive.stiffness)==4,"legacy");
_Static_assert(sizeof(((D6NBatchV2*)0)->rows[0].axis)==4,"identity");
_Static_assert(sizeof(((D6NBatchV2*)0)->rows[0].linear0.x)==8,"row");
int main(void){
    printf("legacy=%zu table=%zu joint=%zu batch=%zu state=%zu\n",
        sizeof(D6XJointV2),sizeof(D6NHostV2),sizeof(D6NJointV2),sizeof(D6NBatchV2),sizeof(D6NStateV2));
    return 0;
}
