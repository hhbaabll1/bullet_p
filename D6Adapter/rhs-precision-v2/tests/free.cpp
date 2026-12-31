// Independent D6Z RHS32 consumer. Shared and single-axis X/Y/Z cases.
// Keep the unprojected axes under host arithmetic, including a sub-FP32-ULP drift.
#include <d6z/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <stdexcept>
#include <string>

namespace {
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" " #x);}while(0)
#define OK(x) do{const auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::to_string(__LINE__)+" " #x " rc="+std::to_string(rc_));}while(0)
using H=D6XHandle;
D6XApiV2 api{};
D6XHostV2 host{};
D6JHostV2 rows{};
D6VHostV2 motion{};
D6ZHostV2 spatial{};
H session=0;
FILE* csv=nullptr;
const btVector3 zero(0,0,0);
const D6TOptionsV2 options{D6T_ABI_V2,sizeof options,3,2,D6T_RESTART,0};
unsigned tests=0,accepted=0,denied=0;
int axis=0,sgn=1,frame=0;
struct Scene {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    btSphereShape shape{.125f};
    btRigidBody body{2,nullptr,&shape,btVector3(1,2,4)};
    d6x::World sim{&dispatcher,&broad,&cfg};
    H w=0,id=0;
    H joint[2]{};
    Scene(const btVector3& p,const btVector3& u,const btVector3& g){
        OK(sim.bind(w));sim.setGravity(g);
        auto& info=sim.getSolverInfo();
        info.m_numIterations=5;info.m_splitImpulse=false;
        info.m_solverMode=0;info.m_leastSquaresResidualThreshold=-1;
        auto t=btTransform::getIdentity();t.setOrigin(p);
        body.setCenterOfMassTransform(t);body.setInterpolationWorldTransform(t);
        body.setFlags(0);body.setActivationState(DISABLE_DEACTIVATION);
        body.setLinearVelocity(u);sim.addRigidBody(&body,1,0);
        OK(sim.track(body,id));
    }
    void attach(int slot,int k,unsigned policy){
        D6InputV1 defaults{};OK(api.defaults(session,&defaults,sizeof defaults));
        D6XJointV2 q{};
        q.version=D6X_ABI_V2;q.size=sizeof q;q.id=201+slot;q.backend=D6X_PGS;
        q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
        q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();q.bodies[1]=id;
        q.desc=defaults.desc;q.desc.axis[k].motion=D6_LOCKED;q.desc.preprocessing=D6_PRE_LEGACY;
        OK(rows.create(session,w,&q,sizeof q,0,policy,&joint[slot]));
    }
    unsigned completed(int k=0){
        D6XJointInfoV2 info{};OK(host.info(w,joint[k],&info,sizeof info));
        return unsigned(info.completed);
    }
    int step(unsigned mode,double dt){
        const D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,dt};
        if(!mode)return motion.step(w,&options,sizeof options,&tick,sizeof tick);
        return spatial.step(w,&options,sizeof options,&tick,sizeof tick,mode);
    }
    double verify(int k,unsigned n,unsigned mode,unsigned policy){
        D6VTraceV2 tr{};OK(motion.read(w,joint[k],&tr,sizeof tr));
        CHECK(tr.body[1].valid && tr.paired.phase.count==1);
        CHECK(tr.paired.phase.completed==n && tr.paired.policy==policy);
        CHECK(completed(k)==n);
        for(int i=0;i<3;++i){
            CHECK(std::isfinite(tr.body[1].after[i]));
            CHECK(tr.body[1].after[i]==body.getCenterOfMassPosition()[i]);
        }
        D6ZInfoV2 z{};
        if(mode){
            OK(spatial.read(w,joint[k],&z,sizeof z));
            CHECK(z.mode==mode && z.completed==n && z.active_count==1);
            if(mode==D6Z_RHS32){
                const unsigned mask=(1u<<axis)|(joint[1]?1u<<((axis+1)%3):0u);
                CHECK(z.position_bytes==8 && z.reserved==(mask<<3));
            }
        }else CHECK(spatial.read(w,joint[k],&z,sizeof z)==D6X_NO_SAMPLE);
        const auto& r=tr.paired.phase.rows[0];
        CHECK(std::isfinite(r.position_total) && std::isfinite(r.velocity_total));
        return std::abs(double(r.velocity_total));
    }
    void close(){
        for(int k=1;k>=0;--k)if(joint[k]){
            OK(host.destroy(w,joint[k]));joint[k]=0;
        }
        OK(sim.untrack(id));id=0;
        sim.removeRigidBody(&body);OK(sim.unbind());w=0;++tests;
    }
    ~Scene(){
        for(int k=1;k>=0;--k)if(joint[k])host.destroy(w,joint[k]);
        if(id)sim.untrack(id);
        if(body.isInWorld())sim.removeRigidBody(&body);
        if(w)sim.unbind();
    }
};

void analytic(){
    // The two free components have independent closed-form semi-implicit trajectories.
    int y=(axis+1)%3,z=(axis+2)%3;
    btVector3 p=zero,u=zero,g=zero,f=zero;
    p[axis]=.03125*sgn;u[axis]=.125*sgn;
    p[y]=2048.*sgn;p[z]=512.*sgn;u[y]=-.25;u[z]=sgn/1024.;
    g[y]=-8.;f[y]=1.125;f[axis]=sgn*3.;
    Scene x(p,u,g);x.attach(0,axis,D6J_SOURCE32);
    long double worstY=0,worstZ=0,worstV=0;
    double peak=0;
    for(frame=1;frame<=512;++frame){
        const auto old=x.body.getCenterOfMassPosition();
        x.body.applyCentralForce(f);
        OK(x.step(D6Z_RHS32,1./97));
        double j=x.verify(0,frame,D6Z_RHS32,D6J_SOURCE32);
        peak=std::max(peak,j);
        const long double h=1.L/97,acc=-8.L+1.125L/2;
        const long double v=-.25L+frame*h*acc;
        const long double yy=p[y]-.25L*frame*h+(frame*(frame+1)/2)*h*h*acc;
        const long double zz=p[z]+frame*h*sgn/1024;
        const auto& a=x.body.getCenterOfMassPosition();
        const auto& b=x.body.getLinearVelocity();
        CHECK(a[z]!=old[z] && b[z]==u[z]);
        CHECK(std::isfinite(b.length2()));
        worstY=std::max(worstY,std::abs(yy-a[y]));
        worstZ=std::max(worstZ,std::abs(zz-a[z]));
        worstV=std::max(worstV,std::abs(v-b[y]));
        CHECK(worstY<2.e-10L && worstZ<2.e-10L && worstV<1.e-11L);
    }
    CHECK(peak>0.1 && std::abs(x.body.getLinearVelocity()[axis])<1.e-5);
    std::fprintf(csv,"analytic,%d,%d,%u,%u,0,512,%.17Lg,%.17Lg,%.17Lg,%.17g\n",
            axis,sgn,unsigned(D6J_SOURCE32),unsigned(D6Z_RHS32),worstY,worstZ,worstV,peak);
    accepted+=512;x.close();
}
void guards(unsigned policy,unsigned retry){
    int z=(axis+2)%3;
    btVector3 p=zero,u=zero,f=zero;
    p[z]=512;p[axis]=.03125;u[axis]=.125;u[z]=1./1024;f[axis]=3;
    Scene x(p,u,zero);x.attach(0,axis,policy);
    x.body.applyCentralForce(f);
    const auto pose=x.body.getCenterOfMassTransform();
    const auto interp=x.body.getInterpolationWorldTransform();
    const auto a=x.body.getAngularVelocity();
    const auto v=x.body.getLinearVelocity();
    const auto torque=x.body.getTotalTorque();
    const auto force=x.body.getTotalForce();
    const int rc=x.step(D6Z_RHS32,1./128);
    CHECK(rc==(sizeof(btScalar)==4 ? D6_INVALID : D6_UNSUPPORTED));
    CHECK(!x.completed() && x.body.getCenterOfMassTransform()==pose);
    CHECK(x.body.getInterpolationWorldTransform()==interp && x.body.getLinearVelocity()==v);
    CHECK(x.body.getAngularVelocity()==a && x.body.getTotalTorque()==torque);
    CHECK(x.body.getTotalForce()==force);
    D6ZInfoV2 sample{};CHECK(spatial.read(x.w,x.joint[0],&sample,sizeof sample)==D6X_NO_SAMPLE);
    ++denied;
    OK(x.step(retry,1./128));
    const double j=x.verify(0,1,retry,policy);
    CHECK(j>.1);
    const double z1=(policy==D6J_SOURCE32 || retry==D6Z_GRID32)?512.:512.+1./131072;
    CHECK(x.body.getCenterOfMassPosition()[z]==z1);
    std::fprintf(csv,"guard,%d,1,%u,%u,%d,1,0,0,0,%.17g\n",axis,policy,retry,rc,j);
    ++accepted;x.close();
}
void shared(bool reverse){
    int y=(axis+1)%3,z=(axis+2)%3;
    btVector3 p=zero,u=zero,f=zero;
    p[z]=512.*sgn;u[z]=sgn/1024.;
    u[axis]=.125;u[y]=-.0625;f[axis]=3;f[y]=-2;
    Scene x(p,u,zero);
    if(reverse)x.attach(1,y,D6J_SOURCE32);
    x.attach(0,axis,D6J_SOURCE32);
    if(!reverse)x.attach(1,y,D6J_SOURCE32);
    double low=1e6;
    for(frame=1;frame<=16;++frame){
        x.body.applyCentralForce(f);OK(x.step(D6Z_RHS32,1./128));
        for(int k=0;k<2;++k)low=std::min(low,x.verify(k,frame,D6Z_RHS32,D6J_SOURCE32));
        CHECK(x.body.getCenterOfMassPosition()[z]==p[z]+frame*sgn/131072.);
        CHECK(x.body.getLinearVelocity()[z]==u[z]);
    }
    CHECK(low>0);
    std::fprintf(csv,"shared_%d,%d,%d,%u,%u,0,16,0,0,0,%.17g\n",int(reverse),
            axis,sgn,unsigned(D6J_SOURCE32),unsigned(D6Z_RHS32),low);
    accepted+=16;x.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);
    csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"case,locked_axis,sign,policy,accepted_mode,rejected_rc,steps,max_loaded_free_dx,max_drift_dx,max_free_dv,impulse_witness\n");
    H mod=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&mod));
    OK(api.acquire(mod,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
    OK(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof motion,&motion));
    OK(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof spatial,&spatial));
    CHECK(spatial.scalar_bytes==sizeof(btScalar));
    for(axis=0;axis<3;++axis){
        if(sizeof(btScalar)==8){
            for(int sign:{-1,1}){
                sgn=sign;analytic();shared(false);shared(true);
            }
            for(unsigned policy:{D6J_MIXED64,D6J_HOST64}){
                guards(policy,0);guards(policy,D6Z_RELATIVE64);guards(policy,D6Z_GRID32);
            }
        }else guards(D6J_SOURCE32,0);
    }
    OK(api.release(session));OK(api.close(mod));OK(api.can_unload());
    CHECK(!std::ferror(csv) && !std::fclose(csv));
    std::printf("RHS22 FREE PASS width=%zu trials=%u accepted_steps=%u rejected=%u\n",sizeof(btScalar),tests,accepted,denied);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"RHS22 FREE FAIL axis=%d sign=%d frame=%d tests=%u %s\n",axis,sgn,frame,tests,e.what());return 1;
}
