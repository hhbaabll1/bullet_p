#include <d6x/library.h>
#include <d6x/original.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <errno.h>

#define REQ(cond) do { if(!(cond)){ fprintf(stderr,"failed %d: %s\n",__LINE__,#cond);return 1; } }while(0)
int main(int argc,char** argv) {
    if(argc!=3)return 2;
    D6XHandle prior=0;
    for(int i=0;i<3;++i) {
        D6XLibrary lib={0};
        REQ(d6x_library_open(&lib,argv[1])==D6_OK);
        D6XApiV2 a=lib.api;
        D6XHandle m=0,s=0,w=0;
        REQ(a.open(argv[2],strlen(argv[2]),&m)==D6_OK);
        REQ(a.acquire(m,D6X_ADVANCED,&s)==D6_OK);
        D6XOriginalV2 o;
        REQ(a.extension(s,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o)==D6_OK);
        REQ(o.supported_context_flags==D6O_CONTEXT_MASK && o.max_rows==20);
        D6OWorld config;
        D6OJoint joint;
        D6OBody body;
        REQ(o.defaults(&config,sizeof config,&body,sizeof body,&joint,sizeof joint)==D6_OK);
        D6InputV1 v;
        REQ(a.defaults(s,&v,sizeof v)==D6_OK && !memcmp(&v.desc,&joint.desc,sizeof v.desc));
        D6XRequestV2 q={D6X_ABI_V2,sizeof q,D6X_ROUTE_ORIGINAL,0,D6X_TGS_WARM,{0,0}};
        D6XCapabilitiesV2 caps;
        REQ(a.capabilities(s,&q,sizeof q,&caps,sizeof caps)==D6_UNSUPPORTED);
        REQ(o.create(s,&config,sizeof config,&w)==D6_OK && w!=prior);
        REQ(o.destroy(prior)==D6X_STALE);
        REQ(a.release(s)==D6_BUSY && a.close(m)==D6_BUSY);
        REQ(d6x_library_close(&lib)==D6_BUSY);
        REQ(waitpid(-1,NULL,WNOHANG)==0);
        REQ(o.destroy(w)==D6_OK);
        REQ(waitpid(-1,NULL,WNOHANG)==-1 && errno==ECHILD);
        REQ(a.release(s)==D6_OK && a.close(m)==D6_OK);
        REQ(d6x_library_close(&lib)==D6_OK && lib.mapping==NULL);
        prior=w;
    }
    puts("PASS three real C11 reloads, live child pin, no zombies, original capability gates, V1 defaults");
    return 0;
}
