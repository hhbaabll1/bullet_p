#include <d6y/motion.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#define REQUIRE(x) do { if(!(x)){fprintf(stderr,"%d: %s\n",__LINE__,#x);return 1;} } while(0)
int main(void){
    D6YApi api={0};
    REQUIRE(d6y_query(D6Y_VERSION-1,sizeof api,&api)==D6_ABI_MISMATCH && !api.step);
    REQUIRE(d6y_query(D6Y_VERSION,sizeof api-1,&api)==D6_BUFFER_SIZE && !api.step);
    REQUIRE(d6y_query(D6Y_VERSION,sizeof api,&api)==D6_OK);
    REQUIRE(api.state_bytes==sizeof(D6YState)&&api.trace_bytes==sizeof(D6YTrace));
    D6YBody body[2]={0};
    body[0].pose.q.w=body[1].pose.q.w=1;
    body[1].inverse_mass=0.5f;
    body[1].inverse_inertia=(D6Vec3){0.5f,1.f/3.f,0.25f};
    D6YJoint joint={0};joint.b=1;
    REQUIRE(api.defaults(&joint.raw,sizeof joint.raw)==D6_OK);
    joint.raw.axis[0].motion=D6_LOCKED;
    joint.raw.frame[0].p.x=0.01f;
    D6YStep s={D6Y_VERSION,sizeof s,2,1,1.f/120,8,8,D6Y_CONTINUE,body,&joint,1};
    D6YState y[2];D6YTrace trace;
    for(int i=0;i<240;++i){
        body[1].force.y=(i/60)%2?-2.f:2.f;
        body[1].torque.z=(i/60)%2?-0.02f:0.02f;
        REQUIRE(api.step(&s,sizeof s,y,2,&trace,1)==D6_OK&&trace.count==1);
        if(!i){
            REQUIRE(fabsf(y[1].position_linear.x-y[1].linear.x)>0.1f);
            REQUIRE(fabsf(y[1].pose.p.x-0.01f)<1.e-6f);
            REQUIRE(y[1].free_linear.y==s.dt);
        }
        body[1].pose=y[1].pose;body[1].linear=y[1].linear;body[1].angular=y[1].angular;
    }
    D6YState before[2];D6YTrace tr;memcpy(before,y,sizeof y);memcpy(&tr,&trace,sizeof tr);
    REQUIRE(api.step(&s,sizeof s,y,1,&trace,1)==D6_CAPACITY);
    REQUIRE(api.step(&s,sizeof s,y,2,&trace,0)==D6_CAPACITY);
    REQUIRE(api.step(&s,sizeof s-1,y,2,&trace,1)==D6_BUFFER_SIZE);
    joint.raw.frame[0].q.w=0;
    REQUIRE(api.step(&s,sizeof s,y,2,&trace,1)==D6_INVALID);
    joint.raw.frame[0].q.w=1;
    body[1].force.z=NAN;
    REQUIRE(api.step(&s,sizeof s,y,2,&trace,1)==D6_INVALID);
    body[1].force.z=0;
    joint.raw.allow_pair_reduction=1;
    REQUIRE(api.step(&s,sizeof s,y,2,&trace,1)==D6_UNSUPPORTED);
    REQUIRE(!memcmp(before,y,sizeof y)&&!memcmp(&tr,&trace,sizeof tr));
    joint.raw.allow_pair_reduction=0;s.restart=D6Y_RESTART;
    REQUIRE(api.step(&s,sizeof s,y,2,NULL,0)==D6_OK);
    s.joint_count=0;s.joints=NULL;
    REQUIRE(api.step(&s,sizeof s,y,2,NULL,0)==D6_OK);
    REQUIRE(y[1].free_linear.y==y[1].linear.y);
    puts("C11 D6Y PASS frames=240 retry=1");
    return 0;
}
