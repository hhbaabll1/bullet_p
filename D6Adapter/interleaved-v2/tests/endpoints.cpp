#include <d6i/host.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include "world_fixture.hpp"
#include <array>

namespace {
D6THostV2 phases{};
D6CHostV2 c{};
constexpr unsigned flags=unsigned(D6T_NATIVE)|unsigned(D6T_INTERLEAVED);
unsigned worlds=0,frames=0,gyro=0,anchors=0,scaled=0,isolated=0;
struct Rig:Case {
    // D6 on body, native P2P(body,b) and TGS Fixed(b,receiver).
    const btTransform id=btTransform::getIdentity();
    const btVector3 one{1,1,1};
    btRigidBody b{1,nullptr,&shape,one},receiver{1,nullptr,&shape,one};
    btPoint2PointConstraint point{body,b,zero,zero};
    btPhysXFixedConstraint fixed{b,receiver,id,id};
    D6TOptionsV2 o{D6T_ABI_V2,sizeof o,4,3,flags,0};
    D6TTraceV2 tr{};
    void add(btRigidBody& x){
        x.setFlags(0);x.setActivationState(DISABLE_DEACTIVATION);sim.addRigidBody(&x,1,0);
    }
    void setup(bool restart){
        sim.setTgsIterations(4,1);sim.setTgsNativeFloatArithmetic(false);
        create();add(b);add(receiver);
        OK(d6::addBulletPGS(sim,point,true));OK(d6::addPhysXTGS(sim,fixed,true));
        if(restart)o.flags|=D6T_RESTART;
        ++worlds;
    }
    D6Status tick(){return phases.step(w,&o,sizeof o,&step,sizeof step);}
    void run(){
        OK(tick());OK(phases.read(w,j,&tr,sizeof tr));
        CHECK(tr.count==1 && tr.integrated==2 && sim.getInterleavedIterationCount()==5);
        ++frames;
    }
    void finish(){
        sim.removeConstraint(&fixed);sim.removeConstraint(&point);
        sim.removeRigidBody(&receiver);sim.removeRigidBody(&b);close();
    }
};
void anchor(int sign,bool restart){
    Rig f;
    btDefaultMotionState state;
    btRigidBody a(0,&state,&f.shape,zero);
    a.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
    f.add(a);H id=0;OK(f.sim.track(a,id));
    f.d.frame_space[0]=D6X_FRAME_COM;f.d.bodies[0]=id;
    f.setup(restart);CHECK(f.tick()!=D6_OK);
    f.o.flags|=D6T_KINEMATIC;
    for(int direction:{sign,-sign}){
        state.m_graphicsWorldTrans.setOrigin(a.getCenterOfMassPosition()+btVector3(direction*step.dt,0,0));
        state.m_graphicsWorldTrans.setRotation(btQuaternion(btVector3(1,0,0),direction*.01f));
        f.run();
        CHECK(a.getLinearVelocity().x()==direction && a.getAngularVelocity().x()*direction>1);
        for(auto* body:{&f.body,&f.b,&f.receiver})CHECK(body->getLinearVelocity().x()*direction>.25);
        CHECK(a.getCenterOfMassTransform()==state.m_graphicsWorldTrans);
        std::fprintf(out,"anchor,%d,%d,%.17g,%.17g,%.17g\n",direction,int(restart),double(a.getAngularVelocity().x()),
            double(f.body.getLinearVelocity().x()),double(f.receiver.getLinearVelocity().x()));++anchors;
    }
    f.sim.removeConstraint(&f.fixed);f.sim.removeConstraint(&f.point);
    OK(h.destroy(f.w,f.j));OK(f.sim.untrack(id));OK(f.sim.untrack(f.a));
    for(auto* p:{&a,&f.body,&f.b,&f.receiver})f.sim.removeRigidBody(p);
    OK(f.sim.unbind());
}
std::array<double,6> spin(int mode,bool restart,bool extra){
    Rig f;
    f.body.setMassProps(1,btVector3(1,2,4));f.body.updateInertiaTensor();
    f.setup(restart);
    // A disconnected, loaded TGS pair cannot affect the shared chain.
    btRigidBody x(1,nullptr,&f.shape,f.one),y(1,nullptr,&f.shape,f.one);
    btPhysXFixedConstraint separate(x,y,f.id,f.id);
    if(extra){
        f.add(x);f.add(y);OK(d6::addPhysXTGS(f.sim,separate,true));
        x.applyCentralForce(btVector3(0,128,0));
    }
    const btVector3 initial(1,-3,2),torque(6,-4,8);
    f.body.setFlags(mode);f.body.setAngularVelocity(initial);
    f.body.applyTorque(torque);f.receiver.applyCentralForce(btVector3(-16,0,0));
    const btScalar dt=step.dt;
    btVector3 delta=zero;
    if(mode==BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT)
        delta=-(f.body.computeGyroscopicForceExplicit(f.sim.getSolverInfo().m_maxGyroscopicForce)*f.body.getInvInertiaTensorWorld())*dt;
    if(mode==BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD)delta=f.body.computeGyroscopicImpulseImplicit_World(dt);
    if(mode==BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY)delta=f.body.computeGyroscopicImpulseImplicit_Body(dt);
    auto expected=initial+f.body.getInvInertiaTensorWorld()*torque*dt+delta;
    f.run();
    auto actual=f.body.getAngularVelocity();
    CHECK((actual-expected).length()<2e-6 && f.body.getFlags()==mode && (!mode || delta.length()>.001));
    if(extra){
        CHECK(btFabs(y.getLinearVelocity().y()-.5f)<1e-6);
        f.sim.removeConstraint(&separate);f.sim.removeRigidBody(&y);f.sim.removeRigidBody(&x);
        ++isolated;
    }
    std::fprintf(out,"spin,%d,%d,%.17g,%.17g,%.17g\n",mode,int(restart),double(delta.length()),
        double(actual.x()),double(expected.x()));
    std::array<double,6> result{actual.x(),actual.y(),actual.z(),f.body.getLinearVelocity().x(),
        f.b.getCenterOfMassPosition().x(),f.receiver.getLinearVelocity().x()};
    ++gyro;f.finish();return result;
}
void scale(bool allow){
    Rig f;
    f.d.desc.axis[0].motion=D6_FREE;
    f.d.desc.axis[0].drive={0,128,4,0,1};f.d.desc.axis[0].target_velocity=16;
    f.d.desc.mass_scale.linear1=.5f;
    f.setup(true);
    f.o.flags|=D6T_WARM;
    D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,7,allow?unsigned(D6_REUSE_ALLOW_SCALED):0u};
    OK(c.configure(f.w,f.j,&opt,sizeof opt));
    CHECK(f.tick()!=D6_OK);
    f.o.flags|=D6T_ALLOW_SCALED;
    for(int i=0;i<4;++i){
        if(i==2){f.body.setMassProps(2,f.one);f.body.updateInertiaTensor();}
        const bool hit=allow && (i%2);
        const auto initial=f.body.getLinearVelocity().x()*(i>=2?2:1)+f.b.getLinearVelocity().x()+f.receiver.getLinearVelocity().x();
        f.run();
        D6CReportV2 report{};OK(c.report(f.w,f.j,&report,sizeof report));
        CHECK(f.tr.position_seed_rows==unsigned(hit) && f.tr.velocity_seed_rows==unsigned(hit));
        const auto end=f.body.getLinearVelocity().x()*(i>=2?2:1)+f.b.getLinearVelocity().x()+f.receiver.getLinearVelocity().x();
        CHECK(btFabs(end-initial-.5*4*step.dt)<2e-6);
        std::fprintf(out,"scaled,%d,%d,%u,%u,%u\n",int(allow),i,report.admission,f.tr.position_seed_rows,f.tr.velocity_seed_rows);
        ++scaled;
    }
    f.finish();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"test,setting,index,sample0,sample1,sample2\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof c,&c));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    for(bool restart:{false,true}){
        for(int sign:{-1,1})anchor(sign,restart);
        for(int mode:{0,int(BT_ENABLE_GYROSCOPIC_FORCE_EXPLICIT),int(BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_WORLD),
                      int(BT_ENABLE_GYROSCOPIC_FORCE_IMPLICIT_BODY)})
            CHECK(spin(mode,restart,false)==spin(mode,restart,true));
    }
    scale(false);scale(true);
    CHECK(worlds==22 && frames==32 && anchors==8 && gyro==16 && isolated==8 && scaled==8);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("CROSS ENDPOINTS PASS worlds=%u frames=%u anchors=%u spins=%u isolated=%u scaled=%u\n",
        worlds,frames,anchors,gyro,isolated,scaled);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"cross endpoints worlds=%u frames=%u %s\n",worlds,frames,e.what());return 1;
}
