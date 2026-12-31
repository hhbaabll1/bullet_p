#include <d6b/prep.h>
#include <stdio.h>
#include <string.h>
#define MUST(x) do{if(!(x))return __LINE__;}while(0)
int main(void) {
    D6BApiV2 api,old;
    memset(&api,0x4c,sizeof api);old=api;
    MUST(d6b_query(0,sizeof api,&api)==D6_ABI_MISMATCH && !memcmp(&api,&old,sizeof api));
    MUST(d6b_query(D6B_ABI_V2,sizeof api-1,&api)==D6_BUFFER_SIZE && !memcmp(&api,&old,sizeof api));
    MUST(!d6b_query(D6B_ABI_V2,sizeof api,&api));
    D6InputV1 in;D6BatchV1 out;
    for(unsigned f=D6B_DRIVE;f<=D6B_D6_DRIVE;f++){
        MUST(!api.defaults(f,0,&in,sizeof in));
        MUST(!api.prepare(f,0,&in,sizeof in,&out,sizeof out,api.capacity(f)));
        printf("family=%u capacity=%u default_rows=%u\n",f,api.capacity(f),out.count);
    }
    MUST(out.count==0);
    in.desc.axis[0].motion=D6_LOCKED;
    MUST(!api.prepare(D6B_D6_DRIVE,0,&in,sizeof in,&out,sizeof out,1));
    MUST(out.count==1 && out.rows[0].kind==D6_ROW_LINEAR_LOCK && out.rows[0].axis==0);
    puts("PASS C11 seven families");return 0;
}
