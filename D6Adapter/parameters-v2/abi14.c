#include <d6u/parameters.h>
#include <stdio.h>
#include <string.h>
#define TEST(x) do { if(!(x)){fprintf(stderr,"C11 at %d: %s\n",__LINE__,#x);return 1;} } while(0)
#define OK(call) TEST((call)==D6_OK)
int main(int argc,char** argv) {
    D6XApiV2 api={0};D6XOriginalV2 o={0};D6UParametersV2 u={0};
    D6XHandle m=0,s=0,w=0;
    TEST(argc==2);
    OK(d6x_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],(uint32_t)strlen(argv[1]),&m));
    OK(api.acquire(m,D6X_ADVANCED,&s));
    OK(api.extension(s,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
    TEST(api.extension(s,D6U_EXT_PARAMETERS,D6PREP_ABI_V1,sizeof u,&u)==D6_ABI_MISMATCH);
    TEST(api.extension(s,D6U_EXT_PARAMETERS,D6X_ABI_V2,sizeof u-1,&u)==D6_BUFFER_SIZE && !u.version);
    OK(api.extension(s,D6U_EXT_PARAMETERS,D6X_ABI_V2,sizeof u,&u));
    TEST(u.version==D6X_ABI_V2 && u.size==sizeof u && u.descriptor_bytes==sizeof(D6DescV1)
         && u.preview_bytes==sizeof(D6UPreviewV2));
    D6OWorld world={0};D6OBody body={0};D6OJoint joint={0};D6UPreviewV2 v={0};
    OK(o.defaults(&world,sizeof world,&body,sizeof body,&joint,sizeof joint));
    body.id=1;joint.id=2;joint.kind=D6O_D6;joint.bodies[0]=0;joint.bodies[1]=1;
    OK(o.create(s,&world,sizeof world,&w));
    OK(o.add_body(w,&body,sizeof body));
    OK(o.add_joint(w,&joint,sizeof joint));
    D6DescV1 p=joint.desc;
    p.frame[0].q.w=0.995f;
    p.axis[0].motion=D6_LOCKED;
    OK(u.preview(w,2,&p,sizeof p,&v,sizeof v));
    TEST(v.input.desc.frame[0].q.w==1.f && v.count==1 && v.revision==1);
    OK(u.set_parameters(w,2,&p,sizeof p));
    OK(u.preview(w,2,&p,sizeof p,&v,sizeof v));
    TEST(v.revision==2);
    OK(o.destroy(w));
    TEST(u.set_parameters(w,2,&p,sizeof p)!=D6_OK);
    OK(api.release(s));
    OK(api.close(m));
    OK(api.can_unload());
    puts("C11 PARAMETER API PASS");
    return 0;
}
