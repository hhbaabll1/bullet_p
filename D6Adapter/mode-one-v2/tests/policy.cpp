// Shared native Y response is orthogonal to the reference D6 X interval.
// The SDK's original 32-frame X trajectory is therefore an independent oracle.
#include <d6m/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
namespace {
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) CHECK((x)==D6_OK)
using H=D6XHandle;
D6XApiV2 api{};
D6XHostV2 host{};
D6KHostV2 k{};
D6CHostV2 cache{};
D6THostV2 t{};
H session=0;
FILE* csv=nullptr;
const btVector3 zero(0,0,0),one(1,1,1);
const auto ident=btTransform::getIdentity();
const D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,1./128};
const char* names[]={"upper","lower","limit_pair"};
int scene,path,n;
unsigned rows=0,guards=0,changes=0;
double maxX=0,maxV=0;
struct State{double x,v;bool valid;};
State sdk[3][33][2]{};
struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape shape{.5f};
    btRigidBody a{2,nullptr,&shape,one},b{1,nullptr,&shape,one},c{1,nullptr,&shape,one};
    btStaticPlaneShape floor{btVector3(0,1,0),0};
    btRigidBody ground{0,nullptr,&floor,zero};
    d6x::World world{&dispatcher,&broad,&config};
    H w=0,ha=0,hb=0,j=0;
    D6XJointV2 d{};
    D6TOptionsV2 o{D6T_ABI_V2,sizeof o,4,2,D6T_NATIVE,0};
    Scene(bool pair=false,bool contact=false){
        OK(world.enablePgsCache());OK(world.bind(w));world.setGravity(zero);
        auto& si=world.getSolverInfo();
        si.m_splitImpulse=false;si.m_solverMode=0;si.m_numIterations=6;
        si.m_leastSquaresResidualThreshold=-1;
        for(auto* f:{&a,&b,&c}){f->setFlags(0);f->setActivationState(DISABLE_DEACTIVATION);}
        if(pair){world.addRigidBody(&a,1,0);OK(world.track(a,ha));}
        if(contact){
            auto pose=ident;pose.setOrigin(btVector3(0,.5,0));b.setCenterOfMassTransform(pose);
            b.setInterpolationWorldTransform(pose);world.addRigidBody(&ground,1,1);
        }else world.addRigidBody(&c,1,0);
        world.addRigidBody(&b,1,contact?1:0);OK(world.track(b,hb));
        D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
        d.version=D6X_ABI_V2;d.size=sizeof d;d.id=4;d.backend=D6X_PGS;d.desc=input.desc;
        d.frame_space[0]=pair?D6X_FRAME_COM:D6X_FRAME_WORLD;d.frame_space[1]=D6X_FRAME_COM;
        d.actor_in_com[0]=d.actor_in_com[1]=d6::identityPose();
        d.bodies[0]=ha;d.bodies[1]=hb;
    }
    void create(){OK(k.create(session,w,&d,sizeof d,0,&j));}
    D6Status run(){return t.step(w,&o,sizeof o,&step,sizeof step);}
    void reject(){
        const auto pose=b.getCenterOfMassTransform();const auto v=b.getLinearVelocity();
        CHECK(run()!=D6_OK);CHECK(pose==b.getCenterOfMassTransform() && v==b.getLinearVelocity());++guards;
    }
    void close(){
        OK(host.destroy(w,j));OK(world.untrack(hb));if(ha)OK(world.untrack(ha));
        for(auto* f:{&a,&b,&c,&ground})if(f->isInWorld())world.removeRigidBody(f);
        OK(world.unbind());
    }
};
struct Watch:btSolverHooks{
    btTypedConstraint* native=nullptr;
    double d6[3][2]{},nativeY[3]{},diag=0;
    int seen=0;
    btSolverRowKey identify(const btTypedConstraint& x,int i)override{return {&x==native?1u:2u,unsigned(i+1)};}
    bool batch(const btSolverEvent& e,const btSolverBatch& pool) override{
        if(e.kind!=BT_HOOK_BEFORE || e.iteration)return true;
        if(pool.size()!=3 || e.phase>2 || e.backend!=BT_HOOK_SI)return false;
        ++seen;
        for(int i=0;i<pool.size();++i){
            btSolverRowSample r;if(!pool.read(i,r))return false;
            if(r.key.owner==1){
                if(btFabs(r.linear[0].y())>.9){
                    nativeY[e.phase]=r.rhs;
                    diag=r.diagonal;
                    if(r.cfm!=0 || r.lower>0 || r.upper<0)return false;
                }
            }else {
                if(r.source<0 || r.source>=2 || r.lower>0 || r.upper<0)return false;
                d6[e.phase][r.source]=r.rhs;
            }
        }
        return true;
    }
    static int call(void* ptr){
        auto& f=*static_cast<Scene*>(ptr);
        return (path?f.run():host.step(f.w,&step,sizeof step))==D6_OK?1:-1;
    }
};
void limits(btScalar erp){
    Scene f(scene==2);
    f.world.getSolverInfo().m_erp=erp;
    f.b.setLinearVelocity(btVector3(scene==1?-1:1,0,0));
    auto offset=ident;offset.setOrigin(btVector3(0,.03125f,0));
    f.c.setCenterOfMassTransform(offset);f.c.setInterpolationWorldTransform(offset);
    // Translation-only particles keep the orthogonal Y guide from producing
    // yaw when the centers separate along X. No angular rows are active.
    if(scene==2){f.a.setMassProps(2,zero);f.a.updateInertiaTensor();}
    for(auto* body:{&f.b,&f.c}){body->setMassProps(1,zero);body->updateInertiaTensor();}
    btGeneric6DofConstraint guide(f.b,f.c,ident,ident,true);
    guide.setLinearLowerLimit(btVector3(1,0,1));guide.setLinearUpperLimit(btVector3(-1,0,-1));
    guide.setAngularLowerLimit(one);guide.setAngularUpperLimit(-one);
    guide.getTranslationalLimitMotor()->m_enableMotor[1]=true;
    guide.getTranslationalLimitMotor()->m_maxMotorForce[1]=1024;
    btJointFeedback fb{};guide.setJointFeedback(&fb);
    auto& x=f.d.desc.axis[0];x.motion=D6_LIMITED;x.lower=-.0625f;x.upper=.0625f;x.limit.bounce_threshold=2;
    f.d.desc.linear_intervals_enabled=1;
    f.create();OK(d6::addBulletPGS(f.world,guide,true));
    if(path==2)f.o.flags|=D6T_RESTART;
    for(n=1;n<=32;++n){
        Watch watch;watch.native=&guide;
        CHECK(btRunWithSolverHooks(f.world,watch,Watch::call,&f)==1);
        CHECK(f.world.getSolverInfo().m_erp==erp && watch.seen==(path?2:1));
        const int start=path?1:0;
        if(n==1){
            CHECK(watch.diag==.5 && std::abs(watch.nativeY[start])==2*erp);
            if(path)CHECK(watch.nativeY[2]==0);
            else CHECK(fb.m_appliedForceBodyB.y()!=0);
            CHECK(f.c.getCenterOfMassPosition().y()!=.03125);
        }
        D6TTraceV2 tr{};
        if(path){
            OK(t.read(f.w,f.j,&tr,sizeof tr));CHECK(tr.count==2);
            for(int i=0;i<2;++i)CHECK(tr.rows[i].position_rhs==watch.d6[1][i] &&
                tr.rows[i].velocity_rhs==watch.d6[2][i]);
        }
        for(int i=0;i<2;++i){
            const auto& body=i?f.b:f.a;
            const double pos=body.getCenterOfMassPosition().x(),vel=body.getLinearVelocity().x();
            const auto& ref=sdk[scene][n][i];CHECK(ref.valid);
            double dx=std::abs(pos-ref.x),dv=std::abs(vel-ref.v);
            maxX=std::max(maxX,dx);maxV=std::max(maxV,dv);
            std::fprintf(csv,"%s,%d,%.9g,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                names[scene],path,double(erp),n,i,pos,vel,ref.x,ref.v,watch.d6[start][0],watch.d6[start][1],
                watch.d6[2][0],watch.d6[2][1],watch.nativeY[start],watch.nativeY[2],watch.diag);
            CHECK(dx<=1e-5 && dv<=1e-4);++rows;
        }
    }
    f.world.removeConstraint(&guide);f.close();
}
// Rotating fixture: the Y error and changing X separation generate real
// torques. A free 1D SDK curve omits those terms. Keep this scene separately
// and test each impulse against the actual three-body momentum and motion.
unsigned tiltedFrames=0;
double peakRotation=0,peakReaction=0;
void rotating(btScalar erp){
    Scene f(true);
    f.world.getSolverInfo().m_erp=erp;
    f.b.setLinearVelocity(btVector3(1,0,0));
    auto offset=ident;offset.setOrigin(btVector3(0,.03125f,0));
    f.c.setCenterOfMassTransform(offset);f.c.setInterpolationWorldTransform(offset);
    btSliderConstraint slider(f.b,f.c,ident,ident,true);
    slider.setLowerLinLimit(1);slider.setUpperLinLimit(-1);
    slider.setLowerAngLimit(1);slider.setUpperAngLimit(-1);
    btJointFeedback fb{};slider.setJointFeedback(&fb);
    auto& x=f.d.desc.axis[0];x.motion=D6_LIMITED;x.lower=-.0625f;x.upper=.0625f;x.limit.bounce_threshold=2;
    f.d.desc.linear_intervals_enabled=1;
    f.create();OK(d6::addBulletPGS(f.world,slider,true));
    if(path==2)f.o.flags|=D6T_RESTART;
    bool impacted=false;
    const auto dt=btScalar(step.dt);
    const btVector3 initial(1,0,0);
    for(n=1;n<=32;++n){
        const auto vb=f.b.getLinearVelocity(),vc=f.c.getLinearVelocity(),pb=f.b.getCenterOfMassPosition();
        if(path)OK(f.run());else OK(host.step(f.w,&step,sizeof step));
        CHECK(f.world.getSolverInfo().m_erp==erp);
        D6XJointInfoV2 diag{};OK(host.info(f.w,f.j,&diag,sizeof diag));
        CHECK(diag.feedback_valid && diag.prepare_calls==unsigned(n));
        const auto* h=diag.force[1];const btVector3 ext(h[0],h[1],h[2]);
        impacted|=ext.length2()>1;
        auto reaction=fb.m_appliedForceBodyA;
        CHECK((f.c.getLinearVelocity()-vc+reaction*dt).length()<1e-5);
        CHECK((f.b.getLinearVelocity()-vb-(ext+reaction)*dt).length()<1e-5);
        CHECK((2*f.a.getLinearVelocity()+f.b.getLinearVelocity()+f.c.getLinearVelocity()-initial).length()<1e-5);
        btVector3 v=f.b.getLinearVelocity();
        if(path){
            D6TTraceV2 tr{};OK(t.read(f.w,f.j,&tr,sizeof tr));
            CHECK(tr.integrated==3 && tr.count==2);
            const auto* motion=tr.position_linear[1];v.setValue(motion[0],motion[1],motion[2]);
        }
        CHECK((f.b.getCenterOfMassPosition()-pb-dt*v).length()<1e-5);
        peakRotation=std::max(peakRotation,double(f.b.getAngularVelocity().length()));
        peakReaction=std::max(peakReaction,double(reaction.length()));
        ++tiltedFrames;
    }
    CHECK(impacted);
    f.world.removeConstraint(&slider);f.close();
}
void topology(bool paired){
    Scene f;
    btPoint2PointConstraint point(f.b,f.c,zero,zero);
    f.d.desc.axis[0].drive={0,128,4,0,1};f.d.desc.axis[0].target_velocity=32;
    f.create();
    D6COptionsV2 options{D6C_ABI_V2,sizeof options,7,0};OK(cache.configure(f.w,f.j,&options,sizeof options));
    f.o.flags|=D6T_WARM|D6T_RESTART;
    OK(d6::addBulletPGS(f.world,point,true));
    for(int i=0;i<8;++i){
        if(i==2)f.world.removeConstraint(&point);
        if(i==4)OK(d6::addBulletPGS(f.world,point,true));
        if(i==6)point.setEnabled(false);
        if(paired)OK(f.run());else OK(host.step(f.w,&step,sizeof step));
        D6CReportV2 d{};OK(cache.report(f.w,f.j,&d,sizeof d));
        if(i%2)CHECK(d.admission==D6_REUSE_READY && d.nonzero_seed_rows==1);
        else{
            CHECK(d.admission==(i?D6_REUSE_TOPOLOGY_CHANGED:D6_REUSE_NO_HISTORY));
            CHECK(!d.nonzero_seed_rows && !d.position_seed_rows && !d.velocity_seed_rows);
            if(i)++changes;
        }
    }
    f.world.removeConstraint(&point);
    btGeneric6DofConstraint g(f.b,f.c,ident,ident,true);
    g.m_useSolveConstraintObsolete=true;
    OK(d6::addBulletPGS(f.world,g,true));f.reject();f.world.removeConstraint(&g);
    f.close();
}
void contacts(){
    Scene f(false,true);
    f.d.desc.frame[0].p.y=.5f;
    f.d.desc.axis[1].drive={0,128,128,0,1};f.d.desc.axis[1].target_velocity=-1;
    f.d.desc.axis[0].drive={0,128,128,0,1};f.d.desc.axis[0].target_velocity=2;
    f.create();
    f.o.flags=D6T_CONTACTS;f.reject();
    f.o.flags=D6T_NATIVE|D6T_CONTACTS|D6T_RESTART|D6T_WARM;f.reject();
    f.o.flags=D6T_NATIVE|D6T_RESTART;f.reject();
    f.o.flags|=D6T_CONTACTS;
    auto& info=f.world.getSolverInfo();
    info.m_frictionCFM=.125;f.reject();info.m_frictionCFM=0;
    info.m_globalCfm=.125;f.reject();info.m_globalCfm=0;
    f.ground.setAnisotropicFriction(btVector3(1,.5,1));f.reject();f.ground.setAnisotropicFriction(one);
    info.m_solverMode=SOLVER_USE_2_FRICTION_DIRECTIONS;
    OK(f.run());CHECK(f.dispatcher.getNumManifolds()==1);
    auto* m=f.dispatcher.getManifoldByIndexInternal(0);CHECK(m->getNumContacts()==1);
    auto& cp=m->getContactPoint(0);
    CHECK(cp.m_appliedImpulse>0);
    cp.m_appliedImpulseLateral2=.375f;
    info.m_solverMode=0;
    OK(f.run());CHECK(f.dispatcher.getManifoldByIndexInternal(0)==m && m->getNumContacts()==1);
    CHECK(m->getContactPoint(0).m_appliedImpulseLateral2==0);
    f.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==4);auto* in=std::fopen(argv[2],"r");CHECK(in);
    char line[768];
    while(std::fgets(line,sizeof line,in)){
        char kind[40],name[40];int frame,body;double x,q,w,v,spin;
        CHECK(std::sscanf(line,"%39[^,],%39[^,],%d,%d,%lf,%lf,%lf,%lf,%lf",kind,name,&frame,&body,&x,&q,&w,&v,&spin)==9);
        if(std::strcmp(kind,"sdk_pgs"))continue;
        for(int i=0;i<3;++i)if(!std::strcmp(name,names[i])){
            CHECK(body>=0 && body<2 && frame>=1 && frame<=32);
            sdk[i][frame][body]={x,v,true};
        }
    }
    std::fclose(in);
    csv=std::fopen(argv[3],"w");CHECK(csv);
    std::fprintf(csv,"scene,path,erp,frame,body,x,v,ref_x,ref_v,d0_p,d1_p,d0_v,d1_v,native_p,native_v,diagonal\n");
    H mod=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&mod));OK(api.acquire(mod,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof t,&t));
    for(scene=0;scene<3;++scene)for(path=0;path<3;++path)
        for(auto erp:{.125f,.375f})limits(erp);
    for(path=0;path<3;++path)for(auto erp:{.125f,.375f})rotating(erp);
    CHECK(tiltedFrames==192 && peakRotation>1e-5 && peakReaction>1);
    std::printf("ROTATING PASS steps=%u peak_spin=%.9g peak_force=%.9g\n",tiltedFrames,peakRotation,peakReaction);
    topology(false);topology(true);contacts();
    CHECK(rows==1152 && guards==8 && changes==6);
    OK(api.release(session));OK(api.close(mod));OK(api.can_unload());
    CHECK(!std::ferror(csv) && !std::fclose(csv));
    std::printf("POLICY PASS limits=%u max_dx=%.9g max_dv=%.9g topology=%u rejected=%u\n",rows,maxX,maxV,changes,guards);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"policy scene=%d path=%d frame=%d %s\n",scene,path,n,e.what());return 1;
}
