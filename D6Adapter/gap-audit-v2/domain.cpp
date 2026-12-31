// Step 22. Real peer constraints share a body with the external joint.
// Keep rejected, no-row and zero-response cases separate from issued rows.
#include "world_fixture.hpp"
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <algorithm>
#include <chrono>
#include <cstdlib>
namespace {
void scene(int route,int family,int index,int scale,int repeat) {
    Case x;
    auto& world=x.sim;

    const btVector3 units(1,1,1);const auto id=btTransform::getIdentity();
    btRigidBody b(1,nullptr,&x.shape,units),c(1,nullptr,&x.shape,units);
    btPoint2PointConstraint point(x.body,b,zero,zero);
    btJointFeedback feedback{};point.enableFeedback(true);point.setJointFeedback(&feedback);
    btPhysXFixedConstraint fixed(x.body,c,id,id);
    bool native=route!=2, physx=route!=1,tgs=route==2||route==4;
    world.setTgsIterations(4,2);world.setTgsNativeFloatArithmetic(false);
    world.getSolverInfo().m_numIterations=6;
    auto& desc=x.d.desc;
    auto& axis=desc.axis[0];
    double mass=scale&1?4.:1.;
    const double mul=scale&2?.375:1.;
    x.body.setMassProps(mass,mass*units);x.body.updateInertiaTensor();
    desc.mass_scale.linear1=mul;desc.mass_scale.angular1=mul;
    x.d.backend=tgs?D6X_TGS:D6X_PGS;
    btTransform t=id;
    double speed=.5;
    int frames=1;
    D6XStepV2 st=step;
    if(family==0){
        axis.motion=D6_LIMITED;
        axis.lower=-.2f;axis.upper=.2f;axis.limit={0,0,.625f,1.f};
        double sign=index<3?1.:-1.;
        t.setOrigin(btVector3(sign*.20002,0,0));
        speed=sign*(1.+((index%3)-1)*.25);
    }else if(family==1){
        axis.motion=D6_FREE;axis.drive={7,1.5f,50,unsigned(index&1),1};
        axis.target_position=.17f;axis.target_velocity=.1f;
        desc.frame[1].p.y=index<2?0:.5f;
    }else if(family==2){
        axis.motion=D6_FREE;desc.angular_locked=2;
        auto a=SIMD_PI+btScalar(index-4)*btScalar(.0001);
        t.setRotation(btQuaternion(btVector3(0,0,1),a));
        x.body.setAngularVelocity(btVector3(0,.025,.03));
        frames=5;
    }else if(family==3){
        float ratios[]={0.f,1.e-10f,1.e-8f,1.e-6f,1.e-4f,1.f,2.f,1.f};
        desc.mass_scale.linear1=ratios[index];
        desc.mass_scale.angular1=ratios[index];
        desc.frame[1].p.y=index==7?4.f:0.f;
    }else{
        float values[]={1.e-12f,1.e-8f,1.e-6f,.0125f,1.f};
        axis.motion=D6_FREE;
        axis.drive={values[index%5],index<5?0.f:values[index%5],3,0,1};
        axis.target_position=.15f;
        st.dt=scale&1?1./1024:1./128;
    }
    for(auto* rb:{&x.body,&b,&c}){
        rb->setCenterOfMassTransform(t);rb->setInterpolationWorldTransform(t);
        rb->setLinearVelocity(btVector3(speed,0,0));rb->setFlags(0);
        rb->setActivationState(DISABLE_DEACTIVATION);
    }
    int rc=k.create(session,x.w,&x.d,sizeof x.d,0,&x.j);
    if(rc){
        if(family<3 || x.j || world.getNumConstraints())throw std::runtime_error("create rc "+std::to_string(rc));
        fprintf(out,"%d,%d,%d,%d,%d,-1,%d,0,0,0,0,%.15g,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0\n",route,family,index,scale,repeat,rc,st.dt);
        OK(world.untrack(x.a));world.removeRigidBody(&x.body);OK(world.unbind());
        return;
    }
    CHECK(x.j);
    if(native){
        world.addRigidBody(&b,1,0);world.addConstraint(&point,true);
        CHECK(world.setConstraintBackend(&point,BT_CONSTRAINT_BACKEND_BULLET).isOk());
    }
    if(physx){
        world.addRigidBody(&c,1,0);world.addConstraint(&fixed,true);
        CHECK(world.setConstraintBackend(&fixed,BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
    }
    for(int frame=0;frame<frames;++frame){
        D6KTraceV2 tr{};
        const auto start=std::chrono::steady_clock::now();
        rc=k.step(x.w,&st,sizeof st,&x.j,1,&tr,sizeof tr,1);
        auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count();
        const auto v=x.body.getLinearVelocity();const auto av=x.body.getAngularVelocity();
        CHECK(std::isfinite(v.length2())&&std::isfinite(av.length2()));
        if(!rc){
            CHECK(int(tr.map.completed)==frame+1 && tr.map.backend==x.d.backend);
            CHECK(world.getInterleavedIterationCount()==(route>=3?6:0));
        }
        const int n=tr.map.input.count;
        CHECK(n>=0 && n<=20);
        for(int j=0;j<std::max(n,1);++j){
            const auto& y=tr.rows[j];
            double impulse=tr.map.final_total[j];
            if(!rc && n>0){
                CHECK(y.ready && std::isfinite(y.response) && std::isfinite(impulse));
                CHECK(impulse>=y.lower-1.e-6 && impulse<=y.upper+1.e-6);
                CHECK(std::isfinite(y.cfm) && std::isfinite(y.inverse_diagonal) && std::isfinite(y.initial_speed));
                if((family==1||family==3)&&desc.mass_scale.linear1>0 && y.response>0){
                    const double l=desc.frame[1].p.y;
                    const double expect=desc.mass_scale.linear1*(1+l*l)/mass;
                    CHECK(std::abs(y.response-expect)<.00002*(1+expect));
                }
            }
            fprintf(out,"%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%lld\n",
                route,family,index,scale,repeat,frame,rc,n,j,int(y.ready),world.getInterleavedIterationCount(),
                st.dt,y.response,y.initial_speed,y.inverse_diagonal,y.cfm,y.initial_bias,y.target_velocity,
                y.position_rhs,y.velocity_rhs,y.last_position_rhs,y.last_velocity_rhs,impulse,double(v.x()),double(av.y()),double(av.z()),(long long)ns);
        }
        if(rc)break;
    }
    if(physx){world.removeConstraint(&fixed);world.removeRigidBody(&c);}
    if(native){world.removeConstraint(&point);world.removeRigidBody(&b);}
    x.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);
    out=fopen(argv[2],"w");CHECK(out);
    fprintf(out,"route,family,index,scale,repeat,frame,rc,count,row,ready,interleaved,dt,response,v0,inverse_diagonal,cfm,bias,target,rhs_p,rhs_v,last_p,last_v,impulse,vx,wy,wz,ns\n");
    H mod=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&mod));OK(api.acquire(mod,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    const int cases[]={6,4,9,8,10};
    for(int route=1;route<=4;route++)for(int f=0;f<5;f++)for(int j=0;j<cases[f];j++)
        for(int m=0;m<4;m++)for(int n=0;n<2;n++){
            try{scene(route,f,j,m,n);}catch(const std::exception& e){fprintf(stderr,"%d %d %d %d %s\n",route,f,j,m,e.what());return 2;}
        }
    OK(api.release(session));OK(api.close(mod));OK(api.can_unload());
    CHECK(!ferror(out)&&!fclose(out));
    return 0;
}catch(const std::exception& e){fprintf(stderr,"%s\n",e.what());return 1;}
