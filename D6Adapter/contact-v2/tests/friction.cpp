// F03-F08. A one-point sphere contact has arm (0,-1/2,0), unchanged
// throughout the two SI phases. In 3A a center P2P transmits the load
// to a migrated Fixed pair without adding torque to the test sphere.
#include <d6f/host.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <BulletCollision/CollisionDispatch/btManifoldResult.h>
#include <BulletCollision/CollisionDispatch/btCollisionObjectWrapper.h>
#include "world_fixture.hpp"
#include <algorithm>
namespace {
D6THostV2 phases{};
const btVector3 X(1,0,0),Y(0,1,0),Z(0,0,1),one(1,1,1),arm(0,-.5f,0);
const btTransform identity=btTransform::getIdentity();
const btScalar dt=btScalar(step.dt);
unsigned passed=0,rejected=0;
const char* label="";
bool crossPath=false;
double worst=0;
void checkVector(const btVector3& value,const btVector3& expected){
    const double err=(value-expected).length();
    worst=std::max(worst,err);
    if(!(err<8e-5))std::fprintf(stderr,"got %.9g %.9g %.9g expected %.9g %.9g %.9g\n",
        double(value.x()),double(value.y()),double(value.z()),
        double(expected.x()),double(expected.y()),double(expected.z()));
    CHECK(err<8e-5);
}
// Public application callback supplies targets relative to manifold body 0.
btRigidBody* sphere=nullptr;
btVector3 belt=zero;
bool malformed=false;
bool conveyor(btManifoldPoint& p,const btCollisionObjectWrapper* a,int,int,
              const btCollisionObjectWrapper*,int,int){
    const int sign=a->getCollisionObject()==sphere?1:-1;
    p.m_contactPointFlags|=BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED;
    p.m_lateralFrictionDir1=X;p.m_lateralFrictionDir2=malformed?X:Z;
    p.m_contactMotion1=sign*belt.x();p.m_contactMotion2=sign*belt.z();
    return true;
}
// In 3A the world advances every dynamic body after each TGS position
// iteration. The sphere is SI-only: the following Fixed sweep modifies b,c
// but cannot change the sphere's velocity sampled from P2P endpoint A.
struct Motion final:btSolverHooks {
    const btTypedConstraint* point=nullptr;
    int count=0;
    btVector3 sum=zero,last=zero;
    btSolverRowKey identify(const btTypedConstraint& x,int i)override{
        return (&x==point && !i)?btSolverRowKey(1,1):btSolverRowKey();
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& rows)override{
        if(e.backend!=BT_HOOK_SI || e.kind!=BT_HOOK_AFTER || e.phase!=BT_HOOK_POSITION)return true;
        if(!e.interleaved || e.iteration!=count || e.dt!=dt || rows.size()!=1)return false;
        btSolverRowSample s;
        if(!rows.read(0,s) || s.key.owner!=1 || s.source!=0)return false;
        last=s.velocity[0];sum+=last;++count;
        return true;
    }
};
struct Rig:Case {
    btDefaultMotionState state;
    btStaticPlaneShape plane{Y,0};
    btRigidBody ground{0,&state,&plane,zero},b{1,nullptr,&shape,one},c{1,nullptr,&shape,one};
    btPoint2PointConstraint point{body,b,zero,zero};
    btPhysXFixedConstraint fixed{b,c,identity,identity};
    ContactAddedCallback previous=gContactAddedCallback;
    D6TOptionsV2 o{D6T_ABI_V2,sizeof o,32,32,unsigned(D6T_NATIVE)|unsigned(D6T_CONTACTS)|unsigned(D6T_RESTART),0};
    btVector3 v0=zero,w0=zero,freeW=zero,torqueImpulse=zero;
    btMatrix3x3 inv;
    bool moving=false;
    explicit Rig(const char* name,unsigned permissions=0){
        label=name;belt=zero;malformed=false;
        sim.setTgsIterations(32,32);sim.setTgsNativeFloatArithmetic(false);
        auto& si=sim.getSolverInfo();
        si.m_numIterations=64;
        si.m_solverMode=SOLVER_USE_2_FRICTION_DIRECTIONS|SOLVER_DISABLE_VELOCITY_DEPENDENT_FRICTION_DIRECTION|
                        SOLVER_ENABLE_FRICTION_DIRECTION_CACHING;
        o.flags|=permissions;
        if(crossPath)o.flags|=D6T_INTERLEAVED;
        auto initial=identity;initial.setOrigin(btVector3(0,.5f,1));
        for(auto* p:{&body,&b,&c}){
            p->setFlags(0);p->setActivationState(DISABLE_DEACTIVATION);
            p->setCenterOfMassTransform(initial);p->setInterpolationWorldTransform(initial);
        }
        if(crossPath){
            sim.addRigidBody(&b,1,0);sim.addRigidBody(&c,1,0);
            OK(d6::addBulletPGS(sim,point,true));OK(d6::addPhysXTGS(sim,fixed,true));
        }
        ground.setFriction(1);body.setFriction(1);
        d.desc.frame[0].p.y=.5f;d.desc.frame[0].p.z=1;
        d.desc.axis[0].motion=D6_FREE;
        d.desc.axis[1].drive={0,128,128,0,1};d.desc.axis[1].target_velocity=-4;
        create();
    }
    void cached(){
        sphere=&body;gContactAddedCallback=conveyor;
        body.setCollisionFlags(body.getCollisionFlags()|btCollisionObject::CF_CUSTOM_MATERIAL_CALLBACK);
    }
    void add(bool kinematic=false,btScalar yaw=0){
        moving=kinematic;
        if(moving){
            ground.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
            ground.setActivationState(DISABLE_DEACTIVATION);
        }
        state.m_graphicsWorldTrans.setRotation(btQuaternion(Y,yaw));
        ground.setCenterOfMassTransform(state.m_graphicsWorldTrans);
        ground.setInterpolationWorldTransform(state.m_graphicsWorldTrans);
        sim.addRigidBody(&ground,1,1);
    }
    void initial(btVector3 v,btVector3 w){
        body.setLinearVelocity(v);body.setAngularVelocity(w);
        if(crossPath){b.setLinearVelocity(v);c.setLinearVelocity(v);}
    }
    D6Status rc=D6_OK;
    static int advance(void* opaque){
        auto& f=*static_cast<Rig*>(opaque);
        f.rc=phases.step(f.w,&f.o,sizeof f.o,&step,sizeof step);
        return f.rc==D6_OK?1:-1;
    }
    void run(bool reject=false,btVector3 delta=btVector3(0,0,0)){
        v0=body.getLinearVelocity();w0=body.getAngularVelocity();inv=body.getInvInertiaTensorWorld();
        freeW=w0+inv*body.getTotalTorque()*dt+delta;
        const auto start=body.getCenterOfMassPosition();
        const auto momentum=v0+(crossPath?b.getLinearVelocity()+c.getLinearVelocity():zero);
        Motion motion;motion.point=&point;
        if(crossPath && !reject){
            const int result=btRunWithSolverHooks(sim,motion,advance,this);
            OK(rc);CHECK(result==1 && motion.count==32);
        }else advance(this);
        if(reject){
            CHECK(rc!=D6_OK);++rejected;
            std::fprintf(out,"%s,%d,%u,%d,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0\n",label,int(crossPath),o.flags,int(rc));
            return;
        }
        OK(rc);
        D6TTraceV2 tr{};OK(phases.read(w,j,&tr,sizeof tr));CHECK(tr.count==1);
        D6XJointInfoV2 info{};OK(h.info(w,j,&info,sizeof info));CHECK(info.feedback_valid);
        const auto drive=btScalar(info.force[1][1])*dt;
        CHECK(drive<-.1);
        if(crossPath)CHECK(sim.getInterleavedIterationCount()==int(o.position_iterations+o.velocity_iterations) && sim.getTgsPreparedRowCount()==6);
        CHECK(dispatcher.getNumManifolds()==1);
        auto* m=dispatcher.getManifoldByIndexInternal(0);CHECK(m->getNumContacts()==1);
        auto& cp=m->getContactPoint(0);
        const auto n=cp.m_appliedImpulse;
        CHECK(n>.1);
        const int sign=m->getBody0()==&body?1:-1;
        friction=(cp.m_lateralFrictionDir1*cp.m_appliedImpulseLateral1+
                  cp.m_lateralFrictionDir2*cp.m_appliedImpulseLateral2)*sign;
        const auto v=body.getLinearVelocity(),omega=body.getAngularVelocity();
        const auto post=v+(crossPath?b.getLinearVelocity()+c.getLinearVelocity():zero);
        const auto surface=ground.getVelocityInLocalPoint(start+arm-ground.getCenterOfMassPosition());
        slip=v+omega.cross(arm)-surface-belt;
        torqueImpulse=inv.inverse()*(omega-freeW)-arm.cross(friction);
        normal=n;
        std::fprintf(out,"%s,%d,%u,0,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
            label,int(crossPath),o.flags,double(drive),double(n),double(friction.x()),double(friction.z()),
            double(v.x()),double(v.y()),double(v.z()),double(omega.x()),double(omega.y()),double(omega.z()),
            double(torqueImpulse.x()),double(torqueImpulse.y()),double(torqueImpulse.z()),
            double(surface.x()),double(belt.x()),double(belt.z()),double(slip.x()),double(slip.z()));
        std::fflush(out);
        checkVector(post-momentum,friction+Y*(n+drive));
        const auto* pv=tr.position_linear[1];
        const btVector3 last(pv[0],pv[1],pv[2]);
        if(crossPath)checkVector(motion.last,last);
        checkVector(body.getCenterOfMassPosition()-start,crossPath?motion.sum*(dt/32):last*dt);
        if(crossPath){
            checkVector(c.getLinearVelocity(),v);
            checkVector(b.getLinearVelocity(),v);
        }
        if(moving)CHECK(ground.getCenterOfMassTransform()==state.m_graphicsWorldTrans);
        ++passed;
    }
    btScalar normal=0;
    btVector3 friction=zero,slip=zero;
    void finish(){
        gContactAddedCallback=previous;sphere=nullptr;
        sim.removeRigidBody(&ground);
        if(crossPath){
            sim.removeConstraint(&fixed);sim.removeConstraint(&point);
            sim.removeRigidBody(&c);sim.removeRigidBody(&b);
        }
        close();
    }
};
void platform(bool rotate,int dir){
    Rig f(rotate?"F03_rotate":"F03_translate",D6T_KINEMATIC_CONTACTS);
    f.add(true);
    auto& pose=f.state.m_graphicsWorldTrans;
    if(rotate)pose.setRotation(btQuaternion(Y,dir*.5f*dt));
    else pose.setOrigin(X*(dir*.5f*dt));
    f.run();
    CHECK((rotate?f.ground.getAngularVelocity().y():f.ground.getLinearVelocity().x())*dir>.45);
    CHECK(f.friction.x()*dir>.1);
    checkVector(f.slip,zero);checkVector(f.torqueImpulse,zero);f.finish();
}
void conveyorSequence(){
    Rig f("F04_conveyor",D6T_CONTACT_MOTION);f.cached();f.add();
    for(int direction:{1,-1,0}){
        belt=btVector3(.125f,0,-.0625f)*direction;
        f.run();checkVector(f.slip,zero);checkVector(f.torqueImpulse,zero);
        CHECK(f.friction.x()*(direction==-1?-1:1)>.03);
    }
    f.finish();
}
btVector3 saturated(const btVector3& velocity,const btVector3& factors,btScalar yaw,btScalar cap){
    const btMatrix3x3 R(btQuaternion(Y,yaw));
    auto impulse=zero;
    for(auto t:{X,Z}){
        const auto axis=R*((t*R)*factors);
        if(axis.length()>.001)impulse-=axis*(velocity.dot(axis)>0?cap:-cap);
    }
    return impulse;
}
void rolling(btScalar roll,btScalar spin,btScalar yaw,btVector3 factors){
    const bool aniso=factors!=one;
    const char* kind=aniso?(factors.x()==0?"F07_zero_axis":yaw==0?"F07_primary":yaw>1?"F07_rotated":"F07_oblique"):
                           (roll==0?"F05_spin_gate":spin==0?"F05_roll":"F05_roll_spin");
    Rig f(kind,unsigned(D6T_TORSION)|(aniso?unsigned(D6T_ANISOTROPIC_ROLLING):0u));
    f.body.setFriction(0);f.body.setRollingFriction(roll);f.body.setSpinningFriction(spin);
    if(aniso)f.ground.setAnisotropicFriction(factors,btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION);
    f.add(false,yaw);
    f.initial(zero,btVector3(4,2,4));f.run();
    const auto cap=btMin(f.normal,btScalar(1));
    checkVector(f.friction,zero);
    checkVector(f.torqueImpulse,roll>0?saturated(f.w0,factors,yaw,roll*cap)-Y*(spin*cap):zero);
    f.finish();
}
double slide(btScalar yaw,bool stick,int iterations=32){
    Rig f(stick?(yaw==0?"F06_stick_primary":yaw>1?"F06_stick_rotated":"F06_stick_oblique"):
                 (yaw==0?"F06_slide_primary":yaw>1?"F06_slide_rotated":"F06_slide_oblique"),D6T_ANISOTROPIC);
    if(iterations!=32){
        label="F06_stick_oblique_64";
        f.o.velocity_iterations=iterations;
        f.sim.setTgsIterations(32,iterations);
        f.sim.getSolverInfo().m_numIterations=32+iterations;
    }
    const btVector3 factors(2,1,.5f);
    f.ground.setAnisotropicFriction(factors,btCollisionObject::CF_ANISOTROPIC_FRICTION);
    f.body.setFriction(.25f);f.add(false,yaw);
    f.initial((X+Z)*(stick?.03125f:4.f),zero);f.run();
    // The coupled oblique direction needs more sweeps to converge.
    // Measure the original budget too and require contraction below.
    if(stick){
        if(!crossPath || yaw!=btScalar(.375) || iterations!=32)checkVector(f.slip,zero);
    }
    else{
        const auto impulse=saturated(f.v0,factors,yaw,.25f*f.normal);
        checkVector(f.friction,impulse);
        if(crossPath){
            // Independent reference for saturated sliding. Sweep 1 applies
            // F to the sphere. Then A/B and B/C average in order; the
            // residual A speed above v0+F/3 shrinks fourfold per sweep.
            const auto average=f.v0+impulse*btScalar(1./3.+8.*(1.-std::pow(.25,32))/(9.*32));
            checkVector(f.body.getCenterOfMassPosition()-btVector3(0,.5f,1),average*dt);
        }
    }
    checkVector(f.torqueImpulse,zero);
    const double residual=f.slip.length();f.finish();
    return residual;
}
void gyro(int mode){
    Rig f(!mode?"F08_torque":mode==BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT?"F08_explicit":
          mode==BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD?"F08_world":"F08_body");
    f.body.setMassProps(1,btVector3(1,2,4));f.body.updateInertiaTensor();
    f.add();
    const btVector3 omega(1,-3,2);
    f.initial(-omega.cross(arm),omega);
    f.body.setFlags(mode);f.body.applyTorque(btVector3(6,-4,8));
    auto delta=zero;
    if(mode==BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT)
        delta=-(f.body.computeGyroscopicForceExplicit(f.sim.getSolverInfo().m_maxGyroscopicForce)*f.body.getInvInertiaTensorWorld())*dt;
    if(mode==BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD)delta=f.body.computeGyroscopicImpulseImplicit_World(dt);
    if(mode==BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY)delta=f.body.computeGyroscopicImpulseImplicit_Body(dt);
    f.run(false,delta);
    CHECK(f.friction.length()>.001 && (!mode || delta.length()>.001));
    checkVector(f.slip,zero);checkVector(f.torqueImpulse,zero);f.finish();
}
void guards(){
    {Rig f("F03_no_platform_permission",D6T_KINEMATIC);f.add(true);f.run(true);f.finish();}
    {Rig f("F04_bad_basis",D6T_CONTACT_MOTION);f.cached();belt=X;malformed=true;f.add();f.run(true);f.finish();}
    {Rig f("F04_no_permission");f.cached();belt=X;f.add();f.run(true);f.finish();}
    {Rig f("F05_no_permission");f.body.setRollingFriction(.1f);f.add();f.run(true);f.finish();}
    {Rig f("F06_zero_scale",D6T_ANISOTROPIC);f.ground.setAnisotropicFriction(btVector3(0,1,1));f.add();f.run(true);f.finish();}
    {Rig f("F06_gram",D6T_ANISOTROPIC);f.ground.setAnisotropicFriction(btVector3(100,1,.01f));
     f.add(false,.75f);f.run(true);f.finish();}
    {Rig f("F06_normal_leak",D6T_ANISOTROPIC);f.body.setAnisotropicFriction(btVector3(2,1,1));
     auto pose=f.body.getCenterOfMassTransform();pose.setRotation(btQuaternion(Z,.5f));
     f.body.setCenterOfMassTransform(pose);f.body.setInterpolationWorldTransform(pose);
     f.add();f.run(true);f.finish();}
    {Rig f("F06_conveyor",unsigned(D6T_ANISOTROPIC)|unsigned(D6T_CONTACT_MOTION));
     f.cached();belt=X;f.ground.setAnisotropicFriction(btVector3(2,1,1));f.add();f.run(true);f.finish();}
    {Rig f("F07_negative",unsigned(D6T_TORSION)|unsigned(D6T_ANISOTROPIC_ROLLING));
     f.body.setRollingFriction(.1f);f.ground.setAnisotropicFriction(btVector3(-1,1,1),btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION);
     f.add();f.run(true);f.finish();}
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"test,cross,flags,status,drive,normal,fx,fz,vx,vy,vz,wx,wy,wz,roll_x,spin_y,roll_z,surface_x,belt_x,belt_z,slip_x,slip_z\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    for(bool cross:{false,true}){
        crossPath=cross;
        for(int sign:{1,-1})for(bool rotate:{false,true})platform(rotate,sign);
        conveyorSequence();
        rolling(.0625f,.03125f,0,one);rolling(.0625f,0,0,one);rolling(0,.03125f,0,one);
        for(btScalar yaw:{btScalar(0),btScalar(SIMD_HALF_PI),btScalar(.375)}){
            slide(yaw,false);const double residual=slide(yaw,true);
            if(cross && yaw==btScalar(.375)){
                const double longer=slide(yaw,true,64);
                CHECK(residual<1.1e-4 && longer<.1*residual && longer<8e-5);
            }
            rolling(.0625f,.03125f,yaw,btVector3(2,1,.5f));
        }
        rolling(.0625f,.03125f,0,btVector3(0,1,.5f));
        for(int mode:{0,int(BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT),int(BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD),
                      int(BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY)})gyro(mode);
        guards();
    }
    CHECK(passed==49 && rejected==18);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("FRICTION PASS frames=%u rejected=%u worst=%.9g\n",passed,rejected,worst);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"friction %s cross=%d passed=%u rejected=%u worst=%.9g %s\n",
        label,int(crossPath),passed,rejected,worst,e.what());return 1;
}
