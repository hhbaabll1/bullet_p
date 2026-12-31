/* Standalone C11 consumer. No Bullet or PhysX headers or host world. */
#include <d6x/original.h>
#include <stdio.h>
#include <string.h>
#define REQUIRE(expr) do { rc=(expr);if(rc!=D6_OK){fprintf(stderr,"%s failed (%d)\n",#expr,rc);goto release;} }while(0)

int main(int argc,char** argv) {
    if(argc!=2){fprintf(stderr,"usage: drive /absolute/path/libD6Prep.so.1.0.0\n");return 2;}
    D6XApiV2 api={0};
    D6XOriginalV2 ext={0};
    D6XHandle provider=0,session=0,world=0;
    D6XRequestV2 req={D6X_ABI_V2,sizeof(req),D6X_ROUTE_ORIGINAL,0,
        D6X_ORIGINAL_SOLVE|D6X_TWO_PHASE|D6X_RESTART|D6X_STORED_DELTA,{0,0}};
    D6XCapabilitiesV2 caps={0};
    D6OWorld settings;
    D6OJoint motor;
    D6OBody body;
    const D6OStep step={D6X_ABI_V2,sizeof(step),1.f/128,1.f/128,1,0};
    D6Status rc;
    REQUIRE(d6x_query(D6X_ABI_V2,sizeof api,&api));
    REQUIRE(api.open(argv[1],(uint32_t)strlen(argv[1]),&provider));
    REQUIRE(api.acquire(provider,D6X_ADVANCED,&session));
    REQUIRE(api.capabilities(session,&req,sizeof req,&caps,sizeof caps));
    REQUIRE(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof ext,&ext));
    REQUIRE(ext.defaults(&settings,sizeof settings,&body,sizeof body,&motor,sizeof motor));
    settings.flags=D6O_RESTART|D6O_WARM|D6O_STORED|D6O_MOVING;
    settings.position_iterations=8;
    settings.velocity_iterations=2;
    REQUIRE(ext.create(session,&settings,sizeof settings,&world));
    body.id=1;
    REQUIRE(ext.add_body(world,&body,sizeof body));
    motor.id=9;
    motor.bodies[1]=body.id;
    motor.options=D6O_SNAPSHOT|D6O_CACHE|D6O_FEEDBACK;
    motor.desc.axis[0].drive=(D6Drive){0,128,8,0,1};
    motor.desc.axis[0].target_velocity=2;
    REQUIRE(ext.add_joint(world,&motor,sizeof motor));
    for(int i=0;i<4;i++) {
        if(i==2) {
            motor.desc.axis[0].target_velocity=-2;
            REQUIRE(ext.update(world,&motor,sizeof motor));
        }
        D6OStats stats;
        D6OResult result;
        D6OState state;
        REQUIRE(ext.step(world,&step,sizeof step,&stats,sizeof stats));
        REQUIRE(ext.result(world,motor.id,&result,sizeof result));
        REQUIRE(ext.state(world,body.id,&state,sizeof state));
        if(stats.completed!=1 || !state.motion_valid || !result.feedback_valid ||
           !result.rows_valid || result.count!=1 || !result.snapshot_valid ||
           !result.cache_valid || result.diag[0].velocity_impulse==0 ||
           (i%2 && (!result.position_seed_rows || !result.velocity_seed_rows))) {
            rc=D6_INTERNAL;goto release;
        }
        printf("frame=%d x=%.8g v=%.8g position_impulse=%.8g velocity_impulse=%.8g seed_masks=%u/%u\n",
               i+1,state.pose.p.x,state.linear.x,result.diag[0].position_impulse,
               result.diag[0].velocity_impulse,result.position_seed_rows,result.velocity_seed_rows);
    }
    REQUIRE(ext.remove_joint(world,motor.id));
    REQUIRE(ext.remove_body(world,body.id));
release:
    if(world){
        char error[384]={0};
        if(rc && ext.last_error(world,error,sizeof error)==D6_OK)fprintf(stderr,"%s\n",error);
        if(ext.destroy(world))rc=D6_INTERNAL;
    }
    if(session && api.release(session))rc=D6_INTERNAL;
    if(provider && api.close(provider))rc=D6_INTERNAL;
    return rc?1:0;
}
