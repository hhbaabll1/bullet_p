/* C11: transform once, then project a backend that returned Y before X. */
#include <d6p/host.h>
#include <stdio.h>
#define REQUIRE(x) do{if(!(x)){fprintf(stderr,"failure at %d: %s\n",__LINE__,#x);return 1;}}while(0)
int main(void) {
    D6PrepApiV1 prep={0};
    D6PolicyApiV1 policy={0};
    D6PApiV2 projection={0};
    REQUIRE(!d6prep_query(D6PREP_ABI_V1,sizeof prep,&prep));
    REQUIRE(!d6policy_query(D6PREP_ABI_V1,sizeof policy,&policy));
    REQUIRE(!d6p_query(D6P_ABI_V2,sizeof projection,&projection));
    D6InputV1 x={0};
    REQUIRE(!prep.defaults(&x,sizeof x));
    x.desc.axis[0].motion=x.desc.axis[1].motion=D6_LOCKED;
    D6BatchV1 raw={0};
    REQUIRE(!prep.prepare(&x,sizeof x,&raw,sizeof raw,D6PREP_MAX_ROWS));
    D6MetricV1 mass={0};
    mass.inverse_mass[0]=mass.inverse_mass[1]=1.f;
    D6PolicyPlanV1 p={0};
    REQUIRE(!policy.transform(&raw,&mass,D6_PRE_ORTHOGONAL,1,0,&p));
    REQUIRE(p.active.count==2 && p.source.count==2);
    D6PInputV2 in={0};
    in.version=D6P_ABI_V2;in.size=sizeof in;in.count=2;in.phases=D6P_SINGLE;
    in.backend_to_active[0]=1;in.backend_to_active[1]=0;
    in.total[0][0]=2.;in.total[0][1]=-3.;
    D6PResultV2 r={0};
    REQUIRE(!projection.project(&p,sizeof p,&in,sizeof in,&r,sizeof r));
    REQUIRE(r.source[0][0]==-3.f && r.source[0][1]==2.f && !r.transform_status);
    printf("source=(%g,%g)\n",r.source[0][0],r.source[0][1]);
    return 0;
}
