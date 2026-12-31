// All eight migrated joints carry a real load. The external D6 is created
// through the prepared V2 interface, including both shaft references.
#include <d6i/host.h>
#include <tgs_joints.hpp>
#include <BulletDynamics/ConstraintSolver/btFixedConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h>
#include "world_fixture.hpp"
#include <algorithm>
#include <memory>

namespace {
D6CHostV2 cache{};
constexpr int positions=16,velocities=32,iterations=positions+velocities;
const char* names[]={"Distance","Fixed","Revolute","Prismatic","Spherical","BuiltinD6","Gear","RackAndPinion"};
const int ordinaryRows[]={1,6,5,5,3,1};
int kind=0,mixed=0,native=0,sign=0,resist=0;
unsigned worlds=0,dual=0,triple=0,shafts=0;
double worst=0;

void near(double a,double b){
    if(!std::isfinite(a) || !std::isfinite(b) || std::abs(a-b)>4e-5){
        std::fprintf(stderr,"observed %.12g expected %.12g\n",a,b);
        CHECK(false);
    }
    worst=std::max(worst,std::abs(a-b));
}

void run(){
    Case f;
    auto& sim=f.sim;
    auto& a=f.body;
    const auto id=btTransform::getIdentity();
    const btVector3 one(1,1,1),X(1,0,0),Y(0,1,0);
    btRigidBody b(1,nullptr,&f.shape,one),c(1,nullptr,&f.shape,one);
    const bool coupled=kind>=6,rack=kind==7;
    if(kind==migrated::Distance){
        auto pose=id;pose.setOrigin(Y);b.setCenterOfMassTransform(pose);b.setInterpolationWorldTransform(pose);
    }
    for(auto* body:{&b,&c}){
        if(body==&c && !mixed)continue;
        body->setFlags(0);body->setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(body,1,0);
    }
    sim.setTgsIterations(positions,velocities);
    sim.setTgsNativeFloatArithmetic(native!=0);
    sim.getSolverInfo().m_numIterations=iterations;
    sim.setDefaultConstraintBackend(BT_CONSTRAINT_BACKEND_BULLET);
    f.d.backend=D6X_TGS;
    auto& drive=f.d.desc;
    drive.limits_are_forces=1;
    if(coupled){
        // Two swing locks and three linear locks leave only Twist free.
        for(auto& axis:drive.axis)axis.motion=D6_LOCKED;
        drive.angular_locked=6;drive.angular_config=D6_SWING_TWIST;
        drive.twist={1024,16,4,0,1};
        drive.angular_target={sign*.6f,0,0,.8f};
    }else{
        drive.axis[0].motion=D6_FREE;
        drive.axis[1].drive={0,128,16,0,1};
        drive.axis[1].target_velocity=sign*8;
    }
    f.create();
    auto* left=sim.getConstraint(0);
    CHECK(dynamic_cast<btPhysXD6Constraint*>(left));
    CHECK(sim.getConstraintBackend(left)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
    D6COptionsV2 options{D6C_ABI_V2,sizeof options,D6C_SNAPSHOT|D6C_CACHE,0};
    OK(cache.configure(f.w,f.j,&options,sizeof options));
    std::unique_ptr<btTypedConstraint> migratedJoint;
    btPhysXGearConstraint gear(a,b,id,id);
    btPhysXRackAndPinionConstraint pinion(a,b,id,id);
    btPhysXCouplingConstraint& link=rack?static_cast<btPhysXCouplingConstraint&>(pinion):gear;
    H follower=0,bodyB=0;
    btTypedConstraint* right=nullptr;
    if(coupled){
        OK(sim.track(b,bodyB));
        auto other=f.d;other.id=32;other.bodies[1]=bodyB;
        other.desc.twist={};other.desc.angular_target=d6::identityPose().q;
        if(rack){other.desc.axis[0].motion=D6_FREE;other.desc.angular_locked=7;}
        OK(k.create(session,f.w,&other,sizeof other,0,&follower));
        right=sim.getConstraint(1);
        CHECK(right!=left && dynamic_cast<btPhysXD6Constraint*>(right));
        CHECK(sim.getConstraintBackend(right)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
        CHECK(link.setRatio(2).isOk());
        CHECK((rack?pinion.setJoints(left,right,f.d.id,other.id):gear.setHinges(left,right,f.d.id,other.id)).isOk());
    }else{
        migratedJoint=migrated::make(migrated::Kind(kind),a,b);
        CHECK(migratedJoint.get()!=left);
        if(kind==migrated::BuiltinD6)CHECK(typeid(*migratedJoint)==typeid(btPhysXD6Constraint));
    }
    btTypedConstraint* joint=coupled?static_cast<btTypedConstraint*>(&link):migratedJoint.get();
    OK(d6::addPhysXTGS(sim,*joint,true));
    CHECK(sim.getConstraintBackend(joint)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
    btPoint2PointConstraint point(a,c,zero,zero);
    btFixedConstraint rigid(a,c,id,id);
    btTypedConstraint* bullet=coupled?static_cast<btTypedConstraint*>(&rigid):&point;
    btJointFeedback fb{};
    if(mixed){
        bullet->setJointFeedback(&fb);
        OK(d6::addBulletPGS(sim,*bullet,true));
        CHECK(sim.getConstraintBackend(bullet)==BT_CONSTRAINT_BACKEND_BULLET);
    }
    const double load=sign*resist*(coupled?(rack?-1.:1.):-4.)*step.dt;
    if(!coupled)b.applyCentralForce(Y*btScalar(load/step.dt));
    else if(rack)b.applyCentralForce(X*btScalar(load/step.dt));
    else b.applyTorque(X*btScalar(load/step.dt));
    OK(h.step(f.w,&step,sizeof step));
    CHECK(sim.getTgsStatus().isOk() && !joint->isPhysXBroken());
    CHECK(sim.getTgsPreparedRowCount()==(coupled?12:1+ordinaryRows[kind]));
    CHECK(sim.getBulletPreparedJointRowCount()==(mixed?(coupled?6:3):0));
    CHECK(sim.getBulletPreparedContactRowCount()==0 && !sim.getContactRouting().getSceneFallbackPairCount());
    CHECK(sim.getInterleavedIterationCount()==(mixed?iterations:0));
    D6XJointInfoV2 info{};OK(h.info(f.w,f.j,&info,sizeof info));
    CHECK(info.backend==D6X_TGS && info.feedback_valid && info.prepare_calls==1 && info.completed==1 && !info.broken);
    D6CReportV2 report{};OK(cache.report(f.w,f.j,&report,sizeof report));
    CHECK(report.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2));
    CHECK(report.active_count==unsigned(coupled?6:1) && !report.had_history && !report.nonzero_seed_rows);
    if(coupled){
        CHECK(link.getStatus().isOk() && link.getReference(0)==left && link.getReference(1)==right);
        D6XJointInfoV2 second{};OK(h.info(f.w,follower,&second,sizeof second));
        CHECK(second.backend==D6X_TGS && second.feedback_valid && !second.broken && second.prepare_calls==1);
        ++shafts;
    }
    // Project the two free rates with M_A = 1 (two-way) or 2 (A+C).
    // Unit masses and axial inertias. The native joint transfers the
    // entire final momentum of C. Gear uses (2,1), rack uses (1,-2).
    const double ja=coupled&&!rack?2:1,jb=coupled?(rack?-2:1):-1;
    const double mass=1+mixed,authored=sign*(coupled?4:16)*step.dt;
    const double lambda=-(ja*authored/mass+jb*load)/(ja*ja/mass+jb*jb);
    const double expectedA=(authored+ja*lambda)/mass,expectedB=load+jb*lambda;
    auto& response=joint->getPhysXTgsFeedback();
    const double motor=(coupled?info.torque[1][0]:info.force[1][1])*step.dt;
    const double ia=(coupled?response.m_torqueA.x():response.m_forceA.y())*step.dt;
    const double ib=(coupled?(rack?response.m_forceB.x():response.m_torqueB.x()):response.m_forceB.y())*step.dt;
    const double ibullet=mixed?(coupled?fb.m_appliedTorqueBodyB.x():fb.m_appliedForceBodyB.y())*step.dt:0;
    const double va=coupled?a.getAngularVelocity().x():a.getLinearVelocity().y();
    const double vb=coupled?(rack?b.getLinearVelocity().x():b.getAngularVelocity().x()):b.getLinearVelocity().y();
    const double vc=mixed?(coupled?c.getAngularVelocity().x():c.getLinearVelocity().y()):0;
    std::fprintf(out,"%s,%d,%d,%d,%d,%d,%d,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g\n",
        names[kind],mixed,native,sign,resist,sim.getTgsPreparedRowCount(),sim.getBulletPreparedJointRowCount(),
        load,motor,ia,ib,ibullet,va,vb,vc,expectedA,expectedB);
    near(motor,authored);near(ia,ja*lambda);near(ib,jb*lambda);
    near(va,expectedA);near(vb,expectedB);near(ja*va+jb*vb,0);
    near(va,motor+ia-ibullet);near(vb,load+ib);
    CHECK(std::abs(ia)>1e-4 && std::abs(ib)>1e-4);
    if(mixed){
        near(vc,expectedA);near(ibullet,vc);CHECK(std::abs(ibullet)>1e-4);
        sim.removeConstraint(bullet);sim.removeRigidBody(&c);++triple;
    }else ++dual;
    sim.removeConstraint(joint);
    if(coupled){OK(h.destroy(f.w,follower));OK(sim.untrack(bodyB));}
    sim.removeRigidBody(&b);f.close();++worlds;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"joint,mixed,native_float,sign,resist,tgs_rows,si_rows,load,motor,joint_a,joint_b,bullet,va,vb,vc,expected_a,expected_b\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    for(kind=0;kind<8;++kind)for(mixed=0;mixed<=1;++mixed)for(native=0;native<=1;++native)
        for(int direction:{-1,1})for(resist=0;resist<=1;++resist){sign=direction;run();}
    CHECK(worlds==128 && dual==64 && triple==64 && shafts==32);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("TGS JOINTS PASS worlds=%u dual=%u triple=%u shafts=%u worst=%.9g\n",worlds,dual,triple,shafts,worst);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"joints world=%u joint=%s mixed=%d native=%d sign=%d load=%d %s\n",
        worlds,kind<8?names[kind]:"done",mixed,native,sign,resist,e.what());return 1;
}
