// Independent consumer of D6External, without Bullet or SDK headers.
// Compare stdout with PhysXBridgePgsExample --mode=<mode> --steps=240 --check.
// The optional --quiet flag matches the original CTest command as well.
#include <d6x/original.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

namespace {
void check(bool ok,const char* what) {
    if(!ok)throw std::runtime_error(what);
}
#define OK(expr) do { D6Status status_=(expr); if(status_!=D6_OK){ \
    std::fprintf(stderr,"status=%d ",int(status_));throw std::runtime_error(#expr);} } while(0)

// The public interface takes principal moments directly. Reproduce the
// original box's two FP32 margin adjustments before evaluating its inertia.
D6Vec3 boxInertia(float mass,D6Vec3 half) {
    const float margin=.1f*std::min(half.x,std::min(half.y,half.z));
    const auto length=[margin](float h){return 2.f*((((h-.04f)+.04f)-margin)+margin);};
    const float x=length(half.x),y=length(half.y),z=length(half.z);
    const float k=mass/12.f;
    return {k*(y*y+z*z),k*(x*x+z*z),k*(x*x+y*y)};
}
bool finite3(D6Vec3 p) {
    return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z);
}
void validate(const D6OState& b) {
    const auto q=b.pose.q;
    const float n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    check(finite3(b.pose.p)&&finite3(b.linear)&&finite3(b.angular)&&std::abs(n-1)<1.e-4f,
          "invalid body state");
}
D6Vec3 pivot(const D6OState& b,float y) {
    // Use the solver's rotation basis directly. Round-tripping through a
    // quaternion would change the FP32 pivot error in the original output.
    const auto axis=b.basis[1],p=b.pose.p;
    return {p.x+y*axis.x,p.y+y*axis.y,p.z+y*axis.z};
}
float distance(D6Vec3 a,D6Vec3 b) {
    const float x=a.x-b.x,y=a.y-b.y,z=a.z-b.z;
    return std::sqrt(x*x+y*y+z*z);
}
struct App {
    bool reverse=false;
    D6XApiV2 api{};
    D6XOriginalV2 ext{};
    D6XHandle module=0,session=0,world=0;
    void init(const char* provider,const std::string& mode){
        OK(d6x_query(D6X_ABI_V2,sizeof api,&api));
        OK(api.open(provider,uint32_t(std::strlen(provider)),&module));
        OK(api.acquire(module,D6X_ADVANCED,&session));
        OK(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof ext,&ext));
        check(ext.state_bytes==sizeof(D6OState)&&ext.result_bytes==sizeof(D6OResult)&&ext.scalar_bytes==4,
              "FP32 ABI mismatch");
        D6OWorld w{};
        D6OBody b{};
        D6OJoint j{};
        OK(ext.defaults(&w,sizeof w,&b,sizeof b,&j,sizeof j));
        w.position_iterations=16;w.velocity_iterations=8;
        w.flags=D6O_ISLANDS;
        if(mode!="cold")w.flags|=D6O_WARM;
        if(mode=="restart"||mode=="scaled")w.flags|=D6O_RESTART;
        if(mode=="scaled")w.flags|=D6O_SCALED;
        w.gravity={0,-9.81f,0};
        OK(ext.create(session,&w,sizeof w,&world));
        b.shape=D6O_BOX;b.dimensions={.15f,.4f,.15f};
        b.flags=D6O_NEVER_SLEEP;b.gyro=8; // Bullet default implicit body gyro
        b.group=0;b.mask=0;
        for(unsigned n=0;n<3;++n){
            const unsigned i=reverse?2-n:n;
            b.id=i+1;
            b.mass=i==1?2.f:i==2?1.f:0.f;
            b.inertia=boxInertia(b.mass,b.dimensions);
            b.pose.p={0,i==1?3.f:i==2?2.f:0.f,0};
            OK(ext.add_body(world,&b,sizeof b));
        }
        D6OJoint p=j;
        D6InputV1 base{};
        OK(api.defaults(session,&base,sizeof base));
        j.id=10;j.kind=D6O_D6;j.bodies[0]=1;j.bodies[1]=2;
        j.disable_collision=1;j.options=D6O_FEEDBACK;
        if(mode!="cold")j.options|=D6O_CACHE;
        j.desc=base.desc;
        auto& d=j.desc;
        d.frame[0].p.y=3;
        d.axis[0].target_position=.5f;d.axis[0].drive={120,24,100,0,1};
        d.axis[1].motion=d.axis[2].motion=D6_LOCKED;d.angular_locked=7;
        if(mode=="scaled")d.mass_scale={.5f,.75f,2,1.25f};
        if(!reverse) OK(ext.add_joint(world,&j,sizeof j));
        p.id=11;p.kind=D6O_P2P;p.bodies[0]=2;p.bodies[1]=3;
        p.disable_collision=1;p.options=D6O_SNAPSHOT;
        p.pivot[0]={0,-.5f,0};p.pivot[1]={0,.5f,0};
        p.use_world_erp=1;p.erp=.2f;p.damping=1;p.clamp=0;
        OK(ext.add_joint(world,&p,sizeof p));
        if(reverse) OK(ext.add_joint(world,&j,sizeof j));
    }
    void run(const std::string& mode,bool quiet){
        constexpr int frames=240;
        constexpr float dt=1.f/128;
        D6OStep step{D6X_ABI_V2,sizeof step,dt,dt,0,0};
        D6OState a{},b{},anchor{};
        D6OResult j{},p{};
        int ready=0,seeded=0;
        float maxError=0,maxY=0;
        if(!quiet)std::puts("step,x,y,p2p_error,d6_force_x,p2p_force_y,cache_ready");
        for(int frame=1;frame<=frames;++frame){
            D6OStats stats{};
            OK(ext.step(world,&step,sizeof step,&stats,sizeof stats));
            check(stats.completed==1&&stats.requested==1&&stats.total==uint64_t(frame)&&
                  stats.position_phases==1&&stats.velocity_phases==1,"wrong phase counts");
            OK(ext.state(world,1,&anchor,sizeof anchor));
            OK(ext.state(world,2,&a,sizeof a));
            OK(ext.state(world,3,&b,sizeof b));
            validate(anchor);validate(a);validate(b);
            check(a.motion_valid&&a.integrated&&b.motion_valid&&b.integrated&&!anchor.motion_valid,
                  "expected exactly two integrated position-motion snapshots");
            check(distance(anchor.pose.p,{})==0&&distance(anchor.linear,{})==0&&anchor.pose.q.w==1,
                  "static anchor moved");
            OK(ext.result(world,10,&j,sizeof j));
            OK(ext.result(world,11,&p,sizeof p));
            check(j.feedback_valid&&p.p2p_valid&&j.rows_valid&&j.count==6&&
                  j.feedback.dt==dt&&p.p2p.dt==dt&&j.feedback.substep==stats.total&&p.p2p.substep==stats.total,
                  "missing rows or feedback");
            check(finite3(j.feedback.force)&&finite3(j.feedback.torque)&&
                  finite3(p.p2p.force[0])&&finite3(p.p2p.torque[0]),"nonfinite reaction");
            const auto x=p.p2p.linear[0],y=p.p2p.linear[1];
            check(x.x==-y.x&&x.y==-y.y&&x.z==-y.z,"unbalanced P2P impulses");
            const float error=distance(pivot(a,-.5f),pivot(b,.5f)),ey=std::abs(a.pose.p.y-3);
            check(error<.02f&&ey<.002f,"excessive joint drift");
            maxError=std::max(maxError,error);maxY=std::max(maxY,ey);
            bool admitted=false;
            if(mode!="cold"){
                check(j.cache_valid,"missing cache report");
                admitted=j.admission==D6_REUSE_READY;
                if(admitted)++ready;
                if(j.position_seed_rows)++seeded;
                if(!admitted)check(!j.position_seed_rows&&!j.velocity_seed_rows,"rejected seed applied");
            }
            if(!quiet&&((frame-1)%30==0||frame==frames))
                std::printf("%d,%.9g,%.9g,%.9g,%.9g,%.9g,%d\n",frame,double(a.pose.p.x),double(a.pose.p.y),
                            double(error),double(j.feedback.force.x),double(p.p2p.force[0].y),int(admitted));
        }
        check(std::abs(a.pose.p.x-.5f)<.05f,"missed drive target");
        std::printf("completed,mode=%s,steps=%d,dt=%.9g,reverse=%d,cache_ready=%d,seeded_frames=%d,max_p2p_error=%.9g,max_y_error=%.9g\n",
                    mode.c_str(),frames,double(dt),int(reverse),ready,seeded,double(maxError),double(maxY));
    }
    void close(){
        OK(ext.destroy(world));world=0;
        OK(api.release(session));session=0;
        OK(api.close(module));module=0;
    }
    ~App(){
        if(world)ext.destroy(world);
        if(session)api.release(session);
        if(module)api.close(module);
    }
};
}
int main(int argc,char** argv){
    if(argc!=3&&(argc!=4||(std::strcmp(argv[3],"--quiet")&&std::strcmp(argv[3],"--reverse"))))return 2;
    const std::string mode=argv[2];
    if(mode!="cold"&&mode!="warm"&&mode!="restart"&&mode!="scaled")return 2;
    App app;
    app.reverse=argc==4 && !std::strcmp(argv[3],"--reverse");
    try{
        app.init(argv[1],mode);
        app.run(mode,argc==4&&!app.reverse);
        app.close();
        return 0;
    }catch(const std::exception& error){
        char detail[512]{};
        if(app.world)app.ext.last_error(app.world,detail,sizeof detail);
        std::fprintf(stderr,"ERROR: %s %s\n",error.what(),detail);
        return 1;
    }
}
