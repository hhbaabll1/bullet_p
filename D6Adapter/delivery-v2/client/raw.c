#include <d6x/api.h>
#include <stdio.h>
#include <string.h>
int main(int argc,char** argv) {
    if(argc!=2){fprintf(stderr,"usage: raw /absolute/path/libD6Prep.so.1\n");return 2;}
    D6XApiV2 api={0};
    D6Status rc=d6x_query(D6X_ABI_V2,sizeof api,&api);
    if(rc!=D6_OK || api.input_bytes!=sizeof(D6InputV1) || api.batch_bytes!=sizeof(D6BatchV1))return 2;
    D6XHandle module=0,session=0;
    D6InputV1 in;
    D6BatchV1 out;
    if((rc=api.open(argv[1],(uint32_t)strlen(argv[1]),&module))!=D6_OK)goto end;
    if((rc=api.acquire(module,0,&session))!=D6_OK)goto end;
    if((rc=api.defaults(session,&in,sizeof in))!=D6_OK)goto end;
    in.desc.axis[0].drive=(D6Drive){0,128,8,0,1};
    in.desc.axis[0].target_velocity=8;
    in.desc.limits_are_forces=1;
    rc=api.prepare(session,&in,sizeof in,&out,sizeof out,1);
    if(rc==D6_OK){
        if(out.count!=1 || out.rows[0].kind!=D6_ROW_DRIVE)return 3;
        printf("external drive: axis=%d, velocity=%g, force_limit=%g\n",
               out.rows[0].axis,out.rows[0].velocity_target,out.rows[0].max_impulse);
    }
end:
    if(session && api.release(session)!=D6_OK)return 4;
    if(module && api.close(module)!=D6_OK)return 5;
    if(rc!=D6_OK){char msg[128];if(api.message(rc,msg,sizeof msg)==D6_OK)fprintf(stderr,"%s\n",msg);}
    return (rc==D6_OK && api.can_unload()==D6_OK)?0:1;
}
