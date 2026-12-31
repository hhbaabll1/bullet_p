#include <d6e/host.h>
#include <d6n/host.h>
#include <stdio.h>
_Static_assert(D6E_EXT_HOST!=D6N_EXT_HOST,"ids");
_Static_assert(sizeof(((D6EInputV2*)0)->inverse_mass[0])==8,"mass");
_Static_assert(sizeof(((D6EInputV2*)0)->inverse_inertia[1][2][1])==8,"tensor");
_Static_assert(sizeof(((D6EResultV2*)0)->position_rhs)==8,"coefficients");
_Static_assert(sizeof(((D6EInputV2*)0)->row.linear0.x)==4,"source row");
int main(void){printf("C11 input=%zu output=%zu api=%zu\n",sizeof(D6EInputV2),sizeof(D6EResultV2),sizeof(D6EHostV2));return 0;}
