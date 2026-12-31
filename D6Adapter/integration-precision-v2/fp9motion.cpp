// Validate the actual motion used at pose submission. The independent
// rotation check composes a 3x3 increment directly in long double.
#include <d6v/host.h>
#include <d6h/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
namespace {
using H=D6XHandle;
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" " #x);}while(0)
#define OK(x) do{const auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::to_string(__LINE__)+" " #x " rc="+std::to_string(rc_));}while(0)
D6XApiV2 api{};
D6XHostV2 host{};
D6JHostV2 rows{};
D6HHostV2 paired{};
D6VHostV2 motion{};
H session=0;
FILE* out=nullptr;
unsigned policy=0,frame=0,total=0,small=0,normal=0,clamped=0,low=0;
const char* scenario="";
double worstR=0,worstI=0;
using Real=long double;
template<class T>
void observe(const btTransform& old,const btRigidBody& body,const D6VTraceV2& tr,double dt) {
    const auto& b=tr.body[1];
    const auto& p=tr.paired.phase;
    CHECK(b.valid && b.bytes==sizeof(T) && !tr.body[0].valid);
    CHECK(tr.paired.policy==policy && p.integrated==2 && p.count==1 && p.completed==frame);
    const Real eps=std::numeric_limits<T>::epsilon();
    const Real hostEps=std::numeric_limits<btScalar>::epsilon();
    const auto& pose=body.getCenterOfMassTransform();
    Real w[3]{},speed2=0;
    for(int i=0;i<3;++i){
        CHECK(b.before[i]==old.getOrigin()[i]);
        CHECK(b.after[i]==pose.getOrigin()[i]);
        const T increment=T(p.position_linear[1][i])*T(dt);
        const T expected=T(b.before[i])+increment;
        CHECK(std::isfinite(b.after[i]) && b.after[i]==double(expected));
        CHECK(p.final_linear[1][i]==body.getLinearVelocity()[i]);
        CHECK(p.final_angular[1][i]==body.getAngularVelocity()[i]);
        low+=b.after[i]!=double(float(b.after[i]));
        w[i]=T(p.position_angular[1][i]);speed2+=w[i]*w[i];
    }
    // For the angular clamp Bullet bounds the rate in the sinc factor.
    // The vector multiplying this factor retains its original magnitude.
    const Real h=T(dt),limit=std::acos(Real(-1))/4;
    Real a=speed2>eps?std::sqrt(speed2):0;
    if(a*h>limit){a=limit/h;++clamped;}
    else if(a<.001L)++small;
    else ++normal;
    const Real scale=a<.001L?h/2-h*h*h*a*a/48:std::sin(a*h/2)/a;
    const Real v[3]={w[0]*scale,w[1]*scale,w[2]*scale};
    const Real c=std::cos(a*h/2),s2=v[0]*v[0]+v[1]*v[1]+v[2]*v[2];
    const Real skew[3][3]={{0,-v[2],v[1]},{v[2],0,-v[0]},{-v[1],v[0],0}};
    double dr=0,di=0;
    for(int i=0;i<3;++i)for(int j=0;j<3;++j){
        const int index=3*i+j;
        CHECK(b.before[3+index]==old.getBasis()[i][j]);
        CHECK(b.after[3+index]==pose.getBasis()[i][j]);
        CHECK(b.inverse[index]==body.getInvInertiaTensorWorld()[i][j]);
        if(sizeof(T)==4)CHECK(b.after[3+index]==double(float(b.after[3+index])));
        Real expected=0,inverse=0,dot=0;
        for(int k=0;k<3;++k){
            const Real R=((k==i?c*c-s2:0)+2*v[i]*v[k]+2*c*skew[i][k])/(c*c+s2);
            expected+=R*b.before[3+3*k+j];
            const Real pair=Real(b.after[3+3*i+k])*b.after[3+3*j+k];
            inverse+=pair*body.getInvInertiaDiagLocal()[k];
            dot+=pair;
        }
        CHECK(std::isfinite(b.inverse[index]) && std::isfinite(b.after[3+index]));
        CHECK(std::abs(dot-Real(i==j))<=12*eps);
        dr=std::max(dr,double(std::abs(expected-b.after[3+index])));
        di=std::max(di,double(std::abs(inverse-b.inverse[index])));
    }
    CHECK(dr<=24*eps && di<=12*hostEps);
    worstR=std::max(worstR,dr);worstI=std::max(worstI,di);
    std::fprintf(out,"%zu,%u,%s,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
        sizeof(btScalar),policy,scenario,frame,b.bytes,dt,double(std::sqrt(speed2)),b.before[0],b.before[1],b.before[2],
        b.after[0],b.after[1],b.after[2],dr,di);
    ++total;
}
void run(const char* name,double speed,unsigned frames,bool load,bool restart){
    scenario=name;
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broad;
    btSphereShape sphere(.125f);
    btRigidBody b(btScalar(1.5),nullptr,&sphere,btVector3(1,2,4));
    d6x::World world(&dispatcher,&broad,&config);
    H w=0,id=0,j=0;
    OK(world.bind(w));world.setGravity(btVector3(0,0,0));
    auto& si=world.getSolverInfo();
    si.m_numIterations=5;si.m_splitImpulse=false;si.m_solverMode=0;
    si.m_leastSquaresResidualThreshold=-1;
    btTransform pose(btQuaternion(btVector3(1,-2,3),btScalar(2.6)),btVector3(.03125,128.125,-32.25));
    if(policy==D6J_SOURCE32)for(int i=0;i<3;++i)for(int k=0;k<3;++k){
        const volatile float value=float(pose.getBasis()[i][k]);
        pose.getBasis()[i][k]=value;
    }
    b.setCenterOfMassTransform(pose);b.setInterpolationWorldTransform(pose);
    b.setFlags(0);b.setActivationState(DISABLE_DEACTIVATION);
    b.setLinearVelocity(btVector3(.125f,-.257f,.611f));
    b.setAngularVelocity(btVector3(2,3,-6)*btScalar(speed/7));
    if(load)b.setDamping(btScalar(.12),btScalar(.07));
    world.addRigidBody(&b,1,0);OK(world.track(b,id));
    D6InputV1 defaults{};OK(api.defaults(session,&defaults,sizeof defaults));
    D6XJointV2 q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.id=71;q.backend=D6X_PGS;
    q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();q.bodies[1]=id;
    q.desc=defaults.desc;q.desc.axis[0].motion=D6_LOCKED;q.desc.preprocessing=D6_PRE_LEGACY;
    OK(rows.create(session,w,&q,sizeof q,0,policy,&j));
    D6TOptionsV2 opt{D6T_ABI_V2,sizeof opt,3,2,restart?unsigned(D6T_RESTART):0u,0};
    for(frame=1;frame<=frames;++frame){
        const double dt=frame%2?1./93:1./127;
        const auto old=b.getCenterOfMassTransform();
        const auto vel=b.getLinearVelocity();
        const auto omega=b.getAngularVelocity();
        const auto inertia=b.getInvInertiaTensorWorld();
        const btVector3 force(-.523f,.437f,-.129f),torque(.31f,-.17f,.67f);
        if(load){b.applyCentralForce(force);b.applyTorque(torque);}
        D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,dt};
        OK(motion.step(w,&opt,sizeof opt,&tick,sizeof tick));
        D6VTraceV2 tr{};OK(motion.read(w,j,&tr,sizeof tr));
        D6HTraceV2 legacy{};OK(paired.read(w,j,&legacy,sizeof legacy));
        CHECK(legacy.phase.completed==tr.paired.phase.completed);
        if(policy==D6J_SOURCE32)observe<float>(old,b,tr,dt);
        else observe<double>(old,b,tr,dt);
        if(load){
            // No constraint acts along world y/z or around the COM.
            // Verify both damping and re-applied loads independently.
            const double tol=policy==D6J_SOURCE32?3e-6:2e-13;
            for(int i=0;i<3;++i){
                if(i!=0){
                    const double v=vel[i]*std::pow(1.-b.getLinearDamping(),dt)+force[i]*b.getInvMass()*dt;
                    CHECK(std::abs(b.getLinearVelocity()[i]-v)<tol*(1+std::abs(v)));
                }
                const double a=omega[i]*std::pow(1.-b.getAngularDamping(),dt)+(inertia*torque)[i]*dt;
                CHECK(std::abs(b.getAngularVelocity()[i]-a)<tol*(1+std::abs(a)));
            }
        }
    }
    OK(host.destroy(w,j));OK(world.untrack(id));world.removeRigidBody(&b);OK(world.unbind());
}
void cases(unsigned v) {
    policy=v;
    const unsigned previous=low;
    run("epsilon",.00001,3,false,true);
    run("taylor",.00099,4,false,false);
    run("sinc",.00101,4,false,true);
    run("clamp",97.,8,false,true);
    run("loads",2.23,96,true,true);
    run("carry",2.23,48,true,false);
    if(policy==D6J_SOURCE32)CHECK(previous==low);
    else CHECK(previous<low);
}
}
int main(int argc,char** argv)try{
    CHECK(argc>=3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"host,policy,case,frame,bytes,dt,speed,x0,y0,z0,x1,y1,z1,rotation_error,inertia_error\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
    OK(api.extension(session,D6H_EXT_HOST,D6H_ABI_V2,sizeof paired,&paired));
    OK(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof motion,&motion));
    cases(D6J_SOURCE32);
    if(sizeof(btScalar)==8){cases(D6J_MIXED64);cases(D6J_HOST64);}
    CHECK(small && normal && clamped);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("FP9 MOTION PASS host=%zu frames=%u small=%u ordinary=%u clamp=%u low=%u rotation=%.9g inertia=%.9g\n",
                sizeof(btScalar),total,small,normal,clamped,low,worstR,worstI);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"FP9 motion policy=%u case=%s frame=%u %s\n",policy,scenario,frame,e.what());return 1;
}
