// Independent momentum and drive-law checks in one real Bullet SI world.
#include <d6m/host.h>
#include <d6x/host.hpp>
#include <pgs_joints.hpp>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <typeinfo>
namespace {
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) do{auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::string(#x)+" status "+std::to_string(rc_)+" line "+std::to_string(__LINE__));}while(0)
using namespace pgs;
using H=D6XHandle;
D6XApiV2 api{};
D6XHostV2 host{};
D6KHostV2 k{};
D6THostV2 phases{};
H session=0;
FILE* csv=nullptr;
const btVector3 zero(0,0,0),one(1,1,1),X(1,0,0),Y(0,1,0);
const btScalar dt=btScalar(1./64);
const D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,1./64};
const std::type_info* exact[]={&typeid(btPoint2PointConstraint),&typeid(btHingeConstraint),
    &typeid(btSliderConstraint),&typeid(btFixedConstraint),&typeid(btGeneric6DofConstraint)};
enum Trial { Forward, Reverse, Load, Removed, Control };
const char* trialNames[]={"forward","reverse","load","removed","control"};
unsigned worlds=0,pairs=0,contacts=0,isolated=0;
Case kind=Point;
Trial trial=Forward;
int policy=0,order=0;
bool otherIsland=false;
void near(const btVector3& a,const btVector3& b){
    if(!((a-b).length()<=btScalar(4e-5)*(1+b.length()))){
        std::fprintf(stderr,"actual %.10g %.10g %.10g expected %.10g %.10g %.10g\n",
            double(a.x()),double(a.y()),double(a.z()),double(b.x()),double(b.y()),double(b.z()));
        throw std::runtime_error("momentum check");
    }
}
void run(){
    const bool contact=kind==Contact,removed=trial==Removed;
    const bool paired=policy!=0,restart=policy==2;
    const btScalar sign=trial==Reverse?-1:1;
    btDefaultCollisionConfiguration conf;
    btCollisionDispatcher dispatcher(&conf);
    btDbvtBroadphase broad;
    btSphereShape sphere(.5f);
    btStaticPlaneShape plane(Y,0);
    btRigidBody a(1,nullptr,&sphere,contact?zero:one);
    btRigidBody b(contact?0:1,nullptr,contact?static_cast<btCollisionShape*>(&plane):&sphere,contact?zero:one);
    btJointFeedback fb{};
    std::unique_ptr<btTypedConstraint> native(makeJoint(kind,a,b));
    btRigidBody c(1,nullptr,&sphere,one),d(1,nullptr,&sphere,one),e(1,nullptr,&sphere,one);
    btPoint2PointConstraint cd(c,d,zero,zero),de(d,e,zero,zero);
    d6x::World sim(&dispatcher,&broad,&conf);
    H w=0,id=0,j=0;
    OK(sim.enablePgsCache());
    OK(sim.bind(w));sim.setGravity(zero);
    auto& si=sim.getSolverInfo();
    si.m_numIterations=otherIsland?1:32;
    si.m_minimumSolverBatchSize=1;
    si.m_leastSquaresResidualThreshold=-1;
    si.m_solverMode=contact?(SOLVER_USE_2_FRICTION_DIRECTIONS|SOLVER_DISABLE_VELOCITY_DEPENDENT_FRICTION_DIRECTION):0;
    if(contact && !paired)si.m_solverMode|=SOLVER_USE_WARMSTARTING;
    si.m_splitImpulse=false;
    const auto initialMode=si.m_solverMode;
    auto add=[&](btRigidBody& rb,int mask){
        rb.setFlags(0);rb.setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(&rb,1,mask);
    };
    if(otherIsland){
        for(auto* rb:{&c,&d,&e})add(*rb,0);
        c.setLinearVelocity(X);
        OK(d6::addBulletPGS(sim,cd,true));OK(d6::addBulletPGS(sim,de,true));
    }
    if(contact){
        auto transform=btTransform::getIdentity();transform.setOrigin(Y*.5);
        a.setCenterOfMassTransform(transform);a.setInterpolationWorldTransform(transform);
        a.setFriction(trial==Load?0:.5);b.setFriction(1);
    }
    // Change body registration too, so that contact ordering is exercised.
    if(order)add(b,contact);
    add(a,contact);
    if(!order)add(b,contact);
    OK(sim.track(a,id));
    auto addJoint=[&](){
        CHECK(native && typeid(*native)==*exact[kind]);
        native->enableFeedback(true);native->setJointFeedback(&fb);
        OK(d6::addBulletPGS(sim,*native,true));
        CHECK(sim.getConstraintBackend(native.get())==BT_CONSTRAINT_BACKEND_BULLET);
    };
    if(order && native)addJoint();
    D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
    D6XJointV2 q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.id=41;q.backend=D6X_PGS;
    q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();q.bodies[1]=id;
    q.desc=input.desc;q.desc.limits_are_forces=1;
    auto drive=[&](unsigned i,float damping,float speed){
        auto& axis=q.desc.axis[i];axis.drive={0,damping,1024,0,1};axis.target_velocity=speed;
    };
    if(contact){
        q.desc.frame[0].p.y=.5f;
        drive(0,32,trial==Control?.125f:float(sign));drive(1,32,-.5f);
    }else drive(1,128,4*float(sign));
    OK(k.create(session,w,&q,sizeof q,0,&j));
    auto* owner=sim.getConstraint(sim.getNumConstraints()-1);
    CHECK(owner!=native.get() && sim.getConstraintBackend(owner)==BT_CONSTRAINT_BACKEND_BULLET);
    if(!order && native)addJoint();
    if(removed){
        if(native)sim.removeConstraint(native.get());
        sim.removeRigidBody(&b);
    }
    const btVector3 load=!contact && trial==Load?-Y:zero;
    if(!removed && !contact)b.applyCentralForce(load/dt);
    const auto before=a.getCenterOfMassPosition();
    if(paired){
        D6TOptionsV2 o{D6T_ABI_V2,sizeof o,32,32,unsigned(D6T_NATIVE)|
            (restart?unsigned(D6T_RESTART):0u)|(contact?unsigned(D6T_CONTACTS):0u),0};
        OK(phases.step(w,&o,sizeof o,&tick,sizeof tick));
        D6TTraceV2 tr{};OK(phases.read(w,j,&tr,sizeof tr));
        CHECK(tr.integrated==2 && tr.position_iterations==32 && tr.velocity_iterations==32);
        CHECK(tr.count==unsigned(contact?2:1) && tr.flags==o.flags);
        for(unsigned i=0;i<tr.count;++i){
            auto& row=tr.rows[i];
            CHECK(row.position_initial==0 && row.velocity_initial==(restart?0:row.position_total));
            CHECK(row.lower==-16 && row.upper==16);
        }
        auto v=tr.position_linear[1];
        near(a.getCenterOfMassPosition()-before,btVector3(v[0],v[1],v[2])*dt);
    }else{
        OK(host.step(w,&tick,sizeof tick));
        near(a.getCenterOfMassPosition()-before,a.getLinearVelocity()*dt);
    }
    CHECK(si.m_numIterations==(otherIsland?1:32) && si.m_solverMode==initialMode);
    CHECK(!sim.getTgsPreparedRowCount() && !sim.getInterleavedIterationCount());
    D6XJointInfoV2 info{};OK(host.info(w,j,&info,sizeof info));
    CHECK(info.feedback_valid && info.backend==D6X_PGS && !info.broken && info.prepare_calls==1);
    const auto* p=info.force[1];
    const auto external=btVector3(p[0],p[1],p[2])*dt;
    const auto va=a.getLinearVelocity(),vb=b.getLinearVelocity();
    btVector3 reaction=zero,friction=zero;
    if(native && !removed){
        reaction=fb.m_appliedForceBodyA*dt;
        near(reaction,-fb.m_appliedForceBodyB*dt);
        near(vb,load-reaction);
        CHECK(reaction.y()*sign<-.5);
        ++pairs;
    }
    if(contact && !removed){
        CHECK(dispatcher.getNumManifolds()==1);
        const auto& m=*dispatcher.getManifoldByIndexInternal(0);
        CHECK(m.getNumContacts()==1 && ((m.getBody0()==&a && m.getBody1()==&b)||
            (m.getBody1()==&a && m.getBody0()==&b)));
        const auto& cp=m.getContactPoint(0);
        const btScalar orientation=m.getBody0()==&a?1:-1;
        reaction=cp.m_normalWorldOnB*(orientation*cp.m_appliedImpulse);
        friction=(cp.m_lateralFrictionDir1*cp.m_appliedImpulseLateral1+
            cp.m_lateralFrictionDir2*cp.m_appliedImpulseLateral2)*orientation;
        CHECK(reaction.y()>0 && friction.length()<=cp.m_combinedFriction*cp.m_appliedImpulse+1e-6);
        if(trial!=Load)CHECK(friction.x()*sign<-.01);
        ++contacts;
    }else CHECK(!dispatcher.getNumManifolds());
    near(va,external+reaction+friction);
    if(!contact){
        // Jdrive = (128/64)(4*sign - va). Equal masses share the load.
        const auto v=Y*(removed?8*sign/3:(8*sign+load.y())/4);
        near(va,v);near(vb,removed?zero:v);
        near(external,8*sign*Y-2*v);
        near(va+vb,external+load);
    }else{
        // Independent sliding and sticking solutions. Mass is one, spin is frozen.
        const btScalar u=trial==Control?.125:sign;
        const btScalar vx=trial==Control?0:sign*((removed||trial==Load)?btScalar(1)/3:btScalar(.25));
        near(va,X*vx-Y*(removed?btScalar(1)/6:0));
        near(external,(X*u-Y*.5-va)*.5);
        near(reaction,removed?zero:Y*.25);
        near(friction,removed||trial==Load?zero:X*(trial==Control?-.0625:-sign*.125));
    }
    if(otherIsland){
        // A single ordinary sweep of this separate native chain cannot
        // equal its 32-sweep limit. The island may choose either row order.
        const auto u=c.getLinearVelocity(),v=d.getLinearVelocity(),z=e.getLinearVelocity();
        near(u,X*.5);near(u+v+z,X);
        CHECK((v==zero+X*.5 && z==zero) || (v==X*.25 && z==X*.25));
        ++isolated;
        sim.removeConstraint(&de);sim.removeConstraint(&cd);
        for(auto* rb:{&c,&d,&e})sim.removeRigidBody(rb);
    }
    std::fprintf(csv,"%s,%s,%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
        names[kind],trialNames[trial],policy,order,int(otherIsland),double(external.x()),double(external.y()),
        double(reaction.y()),double(friction.x()),double(va.x()),double(va.y()),double(vb.y()),double(load.y()));
    ++worlds;
    if(native && !removed)sim.removeConstraint(native.get());
    OK(host.destroy(w,j));OK(sim.untrack(id));
    if(!removed)sim.removeRigidBody(&b);
    sim.removeRigidBody(&a);OK(sim.unbind());
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"constraint,trial,policy,native_first,isolated,drive_x,drive_y,reaction_y,friction_x,velocity_x,velocity_y,other_y,load_y\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    for(policy=0;policy<3;++policy)for(order=0;order<2;++order){
        for(auto type:{Point,Hinge,Slider,Fixed,Generic,Contact}){
            kind=type;
            for(auto load:{Forward,Reverse,Load,Removed,Control}){
                trial=load;
                if(trial!=Control || kind==Contact)run();
            }
        }
        if(policy){kind=Point;trial=Forward;otherIsland=true;run();otherIsland=false;}
    }
    CHECK(worlds==154 && pairs==94 && contacts==24 && isolated==4);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(csv) && !std::fclose(csv));
    std::printf("TRANSMISSION PASS worlds=%u native=%u contacts=%u isolated=%u\n",worlds,pairs,contacts,isolated);
    return 0;
}catch(const std::exception& ex){
    std::fprintf(stderr,"transmission %s %s policy=%d order=%d island=%d: %s\n",
        names[kind],trialNames[trial],policy,order,int(otherIsland),ex.what());return 1;
}
