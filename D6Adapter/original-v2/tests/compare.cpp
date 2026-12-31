// Two independent applications, in one test executable. This side links only
// the frozen original D6/Bullet. The other side is accessed only via its C ABI.
// All comparisons use the FP32 object representation, including signed zero.
#include <d6x/library.h>
#include <d6x/original.h>
#include "btPhysXD6DriveConstraint.h"
#include "btBulletP2PPhaseConstraint.h"
#include "btPhysXTwoPhase.h"
#include "btBulletDynamicsCommon.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>

namespace {
namespace px = physxbridge;
using Joint = btPhysXD6DriveConstraint;
using Point = btBulletP2PPhaseConstraint;
static_assert(sizeof(btScalar)==sizeof(float), "Original comparison is FP32 only");
unsigned samples=0, fields=0, seeds=0, velocitySeeds=0;
const char* label="";
int frame=0;
#define CHECK(x) do { if(!(x)) throw std::runtime_error(#x); } while(0)
#define OK(x) do { const auto rc_=(x); if(rc_!=D6_OK) { std::fprintf(stderr,"status=%d ",int(rc_)); throw std::runtime_error(#x); } } while(0)
void same(float expected,float observed,const char* field) {
    if(!std::isfinite(expected)||std::memcmp(&expected,&observed,sizeof(float))) {
        std::fprintf(stderr,"%s direct=%a external=%a ",field,double(expected),double(observed));
        throw std::runtime_error("FP32 disagreement");
    }
    ++fields;
}
void vec(const btVector3& a,D6Vec3 b,const char* field){
    same(a.x(),b.x,field);same(a.y(),b.y,field);same(a.z(),b.z,field);
}
void vec(const physx::PxVec3& a,D6Vec3 b,const char* field){
    same(a.x,b.x,field);same(a.y,b.y,field);same(a.z,b.z,field);
}
enum Scene { Cold,Warm,Restart,Stored,Scaled,Sort,Hard,Slerp,Wrapped,Contact };
constexpr float dt=1.f/128;
constexpr int steps=12;
constexpr float change=-.125f;
bool useCache(Scene s) { return s==Warm || s==Restart || s==Scaled; }
bool restart(Scene s) { return s==Restart || s==Scaled || s==Contact; }
px::D6Drive source(Scene s) {
    px::D6Drive drive;
    auto& x=drive.axes[0];
    x.targetPosition=.5f;x.driveStiffness=120;x.driveDamping=24;
    x.forceLimit=100;x.driveOutputForce=true;
    drive.angularLocked=7;
    drive.axes[2].motion=px::LinearMotion::Locked;
    if(s!=Contact)drive.axes[1].motion=px::LinearMotion::Locked;
    if(s==Wrapped)drive.frame0.p.y=3;
    if(s==Sort)drive.preprocessing=px::PreprocessMode::SortOnly;
    if(s==Hard)drive.preprocessing=px::PreprocessMode::HardOrthogonalize;
    if(s==Slerp){
        drive.angularLocked=0;
        drive.preprocessing=px::PreprocessMode::ImprovedSlerp;
        drive.angularConfig=px::AngularDriveConfig::Slerp;
        drive.angularVelocity=physx::PxVec3(.125f,-.25f,.5f);
        drive.slerpDrive.stiffness=16;
        drive.slerpDrive.damping=4;
        drive.slerpDrive.outputForce=true;
    }
    if(s==Scaled){
        drive.massScale.linear0=.5f;drive.massScale.angular0=.75f;
        drive.massScale.linear1=2;drive.massScale.angular1=1.25f;
    }
    return drive;
}

struct Direct {
    px::TwoPhaseContext ctx;
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    px::TwoPhasePGS solver{ctx};
    px::TwoPhaseWorld world{ctx,&dispatcher,&broad,&solver,&cfg};
    btSphereShape sphere{.5f};
    btBoxShape box{btVector3(10,.5f,10)};
    btRigidBody floor{0,nullptr,&box}, anchor{0,nullptr,&sphere};
    btRigidBody body{1,nullptr,&sphere,btVector3(.1f,.1f,.1f)};
    btRigidBody other{1,nullptr,&sphere,btVector3(.1f,.1f,.1f)};
    px::D6Drive config;
    std::unique_ptr<Joint> joint;
    std::unique_ptr<Point> point;
    bool contacts;
    void insert(btRigidBody& b,float y,bool collide) {
        b.setFlags(0);
        b.setActivationState(DISABLE_DEACTIVATION);
        btTransform t=btTransform::getIdentity();
        t.setOrigin(btVector3(0,y,0));b.setCenterOfMassTransform(t);
        world.addRigidBody(&b,1,collide?1:0);
    }
    explicit Direct(Scene scene):config(source(scene)),contacts(scene==Contact){
        world.setGravity(btVector3(0,-10,0));
        ctx.positionIterations=16;ctx.velocityIterations=8;
        ctx.solvePgsIslandsSeparately=true;
        ctx.warmStartPgs=useCache(scene);
        // X motion changes the static-side Y/Z lock arms every step.
        ctx.allowMovingPgsWarmStart=useCache(scene);
        ctx.restartPgsVelocityFromZero=restart(scene);
        ctx.useStoredPgsImpulseDelta=scene==Stored;
        ctx.allowScaledPgsWarmStart=scene==Scaled;
        ctx.allowPgsContacts=contacts;
        if(contacts){floor.setFriction(1);insert(floor,-.5f,true);}
        insert(anchor,0,false);
        insert(body,contacts?.45f:scene==Wrapped?3.f:0.f,contacts);
        if(scene==Wrapped)insert(other,2,false);
        joint.reset(new Joint(ctx,anchor,body,config));
        joint->setForceFeedbackEnabled(true);
        joint->setImpulseCacheEnabled(useCache(scene));
        joint->setImpulseSnapshotEnabled(true);
        world.addConstraint(joint.get(),true);
        if(scene==Wrapped){
            Point::Parameters p;p.pivotA.setY(-.5f);p.pivotB.setY(.5f);
            point.reset(new Point(ctx,body,other,p));
            point->setResultSnapshotEnabled(true);
            world.addConstraint(point.get(),true);
        }
    }
    ~Direct(){
        if(point){world.removeConstraint(point.get());world.removeRigidBody(&other);}
        world.removeConstraint(joint.get());
        world.removeRigidBody(&body);world.removeRigidBody(&anchor);
        if(contacts)world.removeRigidBody(&floor);
    }
    void advance(){
        if(frame==7){config.axes[0].targetPosition=change;joint->setParameters(config);}
        CHECK(world.stepSimulation(dt,0,dt)==1);
    }
};

D6XOriginalV2 ext{};
D6XHandle session=0;
D6XLibrary library{};
D6XHandle module=0;
struct External {
    D6XHandle key=0;
    D6OJoint motor{};
    D6OBody base{};
    D6OStats stats{};
    void add(uint64_t id,float y,bool fixed,bool collide,bool floor=false) {
        D6OBody b=base;
        b.id=id;b.shape=floor?D6O_BOX:D6O_SPHERE;
        b.dimensions=floor?D6Vec3{10,.5f,10}:D6Vec3{.5f,0,0};
        b.mass=fixed?0.f:1.f;
        b.inertia=fixed?D6Vec3{}:D6Vec3{.1f,.1f,.1f};
        b.pose.p.y=y;b.group=1;b.mask=collide?1:0;
        b.friction=floor?1.f:.5f;
        OK(ext.add_body(key,&b,sizeof b));
    }
    void init(Scene s){
        D6OWorld cfg{};
        OK(ext.defaults(&cfg,sizeof cfg,&base,sizeof base,&motor,sizeof motor));
        cfg.flags=D6O_ISLANDS;
        cfg.position_iterations=16;cfg.velocity_iterations=8;
        cfg.gravity={0,-10,0};
        if(useCache(s))cfg.flags|=D6O_WARM|D6O_MOVING;
        if(restart(s))cfg.flags|=D6O_RESTART;
        if(s==Scaled)cfg.flags|=D6O_SCALED;
        if(s==Stored)cfg.flags|=D6O_STORED;
        if(s==Contact)cfg.flags|=D6O_CONTACTS;
        OK(ext.create(session,&cfg,sizeof cfg,&key));
        D6OWorld actual{};
        OK(ext.get_world(key,&actual,sizeof actual));
        CHECK(actual.flags==cfg.flags && actual.position_iterations==16 && actual.velocity_iterations==8);
        if(s==Contact)add(4,-.5f,true,true,true);
        add(1,0,true,false);
        add(2,s==Contact?.45f:s==Wrapped?3.f:0.f,false,s==Contact);
        if(s==Wrapped)add(3,2,false,false);
        D6OJoint p=motor;
        motor.id=11;motor.bodies[0]=1;motor.bodies[1]=2;
        motor.disable_collision=1;motor.options=D6O_SNAPSHOT|D6O_FEEDBACK;
        if(useCache(s))motor.options|=D6O_CACHE;
        D6InputV1 raw{};
        OK(library.api.defaults(session,&raw,sizeof raw));
        auto& d=motor.desc;
        d=raw.desc;
        d.axis[0].target_position=.5f;
        d.axis[0].drive={120,24,100,0,1};
        d.axis[2].motion=D6_LOCKED;
        if(s!=Contact)d.axis[1].motion=D6_LOCKED;
        d.angular_locked=7;
        if(s==Wrapped)d.frame[0].p.y=3;
        if(s==Scaled)d.mass_scale={.5f,.75f,2,1.25f};
        if(s==Sort)d.preprocessing=D6_PRE_SORT;
        if(s==Hard)d.preprocessing=D6_PRE_ORTHOGONAL;
        if(s==Slerp){
            d.preprocessing=D6_PRE_IMPROVED_SLERP;
            d.angular_locked=0;d.angular_config=D6_SLERP;
            d.angular_velocity={.125f,-.25f,.5f};
            d.slerp={16,4,1000,0,1};
        }
        OK(ext.add_joint(key,&motor,sizeof motor));
        if(s==Wrapped){
            p.id=12;p.kind=D6O_P2P;p.disable_collision=1;
            p.bodies[0]=2;p.bodies[1]=3;p.options=D6O_SNAPSHOT;
            p.use_world_erp=1;p.erp=.2f;p.damping=1;p.clamp=0;
            p.pivot[0].y=-.5f;p.pivot[1].y=.5f;
            OK(ext.add_joint(key,&p,sizeof p));
        }
    }
    void advance(){
        if(frame==7){
            motor.desc.axis[0].target_position=change;
            OK(ext.update(key,&motor,sizeof motor));
            D6OJoint now{};
            OK(ext.get_joint(key,11,&now,sizeof now));
            same(change,now.desc.axis[0].target_position,"target");
        }
        D6OStep input{D6X_ABI_V2,sizeof input,dt,dt,0,0};
        OK(ext.step(key,&input,sizeof input,&stats,sizeof stats));
        CHECK(stats.requested==1 && stats.completed==1 && stats.total==uint64_t(frame));
        CHECK(stats.position_phases==1 && stats.velocity_phases==1);
    }
    void close(){
        OK(ext.destroy(key));key=0;
    }
    ~External(){
        if(key){
            char detail[512]{};
            if(ext.last_error(key,detail,sizeof detail)==D6_OK)std::fprintf(stderr,"external: %s\n",detail);
            ext.destroy(key);
        }
    }
};

void compareBody(D6XHandle key,uint64_t id,const btRigidBody& b,const px::TwoPhaseContext& ctx){
    D6OState s{};
    OK(ext.state(key,id,&s,sizeof s));
    CHECK(s.id==id);
    for(int i=0;i<3;++i)vec(b.getCenterOfMassTransform().getBasis().getColumn(i),s.basis[i],"basis");
    CHECK(s.motion_valid && s.motion_substep==ctx.completedFeedbackSubsteps && s.integrated);
    bool matched=false;
    for(const auto& m:ctx.motion) if(m.body==&b){
        matched=true;
        vec(m.linear,s.position_linear,"phase 1 v");vec(m.angular,s.position_angular,"phase 1 w");
        vec(m.finalLinear,s.final_linear,"phase 2 v");vec(m.finalAngular,s.final_angular,"phase 2 w");
    }
    CHECK(matched);
    vec(b.getCenterOfMassPosition(),s.pose.p,"position");
    const auto q=b.getOrientation();
    same(q.x(),s.pose.q.x,"qx");same(q.y(),s.pose.q.y,"qy");
    same(q.z(),s.pose.q.z,"qz");same(q.w(),s.pose.q.w,"qw");
    vec(b.getLinearVelocity(),s.linear,"linear");
    vec(b.getAngularVelocity(),s.angular,"angular");
    vec(b.getTotalForce(),s.force,"force");vec(b.getTotalTorque(),s.torque,"torque");
    vec(b.getInvInertiaDiagLocal(),s.inverse_inertia,"inverse inertia");
    same(b.getInvMass(),s.inverse_mass,"inverse mass");
}

void compareRows(const px::D6DriveRows& rows,const D6RowV1* encoded){
    for(int i=0;i<rows.count;++i){
        const auto& a=rows.rows[i];
        const auto& b=encoded[i];
        CHECK(int(rows.ids[i].kind)==int(b.kind) && rows.ids[i].axis==b.axis);
        CHECK(a.solveHint==b.solve_hint && a.flags==b.flags);
        vec(a.linear0,b.linear0,"Jv0");vec(a.angular0,b.angular0,"Jw0");
        vec(a.linear1,b.linear1,"Jv1");vec(a.angular1,b.angular1,"Jw1");
        same(a.geometricError,b.geometric_error,"geometric error");
        same(a.velocityTarget,b.velocity_target,"velocity target");
        same(a.minImpulse,b.min_impulse,"min impulse");same(a.maxImpulse,b.max_impulse,"max impulse");
    }
}

void comparePoint(D6XHandle key,const Point& p){
    D6OResult r{};
    OK(ext.result(key,12,&r,sizeof r));
    Point::ResultSnapshot a;
    CHECK(r.p2p_valid && p.tryGetResultSnapshot(a) && a.substep==r.p2p.substep);
    same(a.dt,r.p2p.dt,"p2p dt");
    vec(a.positionImpulse,r.p2p.position_impulse,"p2p position");
    vec(a.velocityImpulse,r.p2p.velocity_impulse,"p2p velocity");
    vec(a.forceA,r.p2p.force[0],"p2p force A");vec(a.forceB,r.p2p.force[1],"p2p force B");
    vec(a.torqueA,r.p2p.torque[0],"p2p torque A");vec(a.torqueB,r.p2p.torque[1],"p2p torque B");
    CHECK(a.forceA.length2()>0);
}

void compareMotor(D6XHandle key,const Joint& j,bool cache){
    D6OResult r{};
    OK(ext.result(key,11,&r,sizeof r));
    CHECK(r.id==11 && r.kind==D6O_D6 && r.rows_valid && r.feedback_valid && r.snapshot_valid);
    CHECK(r.count==unsigned(j.getPreparedRows().count) && r.source_count==unsigned(j.getSourceRows().count));
    CHECK(r.count>0 && r.count<=20 && r.source_count<=20 && r.revision==j.getParameterRevision());
    compareRows(j.getSourceRows(),r.source);
    compareRows(j.getPreparedRows(),r.prepared);
    for(unsigned i=0;i<r.count;++i){
        const auto& a=j.diagnostics[i];const auto& b=r.diag[i];
        same(a.response,b.response,"response");same(a.initialSpeed,b.initial_speed,"initial speed");
        same(a.positionRhs,b.position_rhs,"position RHS");same(a.velocityRhs,b.velocity_rhs,"velocity RHS");
        same(a.inverseDiagonal,b.inverse_diagonal,"inverse diagonal");same(a.cfm,b.cfm,"CFM");
        same(a.lower,b.lower,"lower");same(a.upper,b.upper,"upper");
        same(a.positionImpulse,b.position_impulse,"position impulse");
        same(a.velocityImpulse,b.velocity_impulse,"velocity impulse");
        for(unsigned k=0;k<r.source_count;++k)
            same(j.getRowTransform().weights[i][k],r.weights[i][k],"prepared basis");
    }
    Joint::ForceFeedbackSnapshot feedback;
    CHECK(j.tryGetForceFeedback(feedback) && r.feedback.substep==feedback.substep);
    vec(feedback.value.force,r.feedback.force,"D6 force");
    vec(feedback.value.torque,r.feedback.torque,"D6 torque");
    vec(feedback.body0WorldOffset,r.feedback.offset,"D6 offset");
    px::D6ImpulseSnapshot history;
    CHECK(j.tryGetImpulseSnapshot(history) && history.substep==r.snapshot_substep);
    CHECK(history.parameterRevision==r.snapshot_revision && unsigned(history.sourceCount)==r.source_count);
    same(history.dt,r.snapshot_dt,"snapshot dt");
    for(int i=0;i<history.sourceCount;++i){
        same(history.entries[i].positionImpulse,r.source_position[i],"source position");
        same(history.entries[i].velocityImpulse,r.source_velocity[i],"source velocity");
    }
    Joint::ImpulseCacheReport report;
    CHECK(j.tryGetImpulseCacheReport(report)==cache && bool(r.cache_valid)==cache);
    if(!cache)return;
    CHECK(r.had_history==report.hadHistory && r.cache_substep==report.substep);
    CHECK(int(report.admission)==r.admission && int(report.capture)==r.capture);
    CHECK(r.position_seed_rows==report.positionSeedRows && r.velocity_seed_rows==report.velocitySeedRows);
    CHECK(r.candidate.count==unsigned(report.candidate.count));
    for(unsigned i=0;i<r.candidate.count;++i){
        same(report.candidate.position[i],r.candidate.position[i],"cache position");
        same(report.candidate.velocity[i],r.candidate.velocity[i],"cache velocity");
        if((r.position_seed_rows&(1u<<i)) && r.candidate.position[i]!=0)++seeds;
        if((r.velocity_seed_rows&(1u<<i)) && r.candidate.velocity[i]!=0)++velocitySeeds;
    }
}

// Two nonorthogonal locks. At one velocity sweep, a continuation retains
// a residual. Restart must give zero without changing position integration.
void restartWitness(){
    const btVector3 original(.03f,.02f,0);
    btVector3 moved(0,0,0);
    float residual=0;
    for(int mode=0;mode<2;++mode){
        label=mode?"restart-pair":"continue-pair";frame=1;
        Direct d(Cold);
        External e;e.init(Cold);
        d.world.setGravity(btVector3(0,0,0));
        d.ctx.positionIterations=100;d.ctx.velocityIterations=1;
        d.ctx.restartPgsVelocityFromZero=bool(mode);
        auto t=btTransform::getIdentity();
        t.setOrigin(original);
        d.body.setCenterOfMassTransform(t);
        px::D6Drive p;
        p.axes[0].motion=px::LinearMotion::Locked;
        d.joint->setParameters(p);
        p.frame0.q=p.frame1.q=physx::PxQuat(.8f,physx::PxVec3(0,0,1));
        Joint angled(d.ctx,d.anchor,d.body,p);
        d.world.addConstraint(&angled,true);
        struct Detach {
            px::TwoPhaseWorld& w; Joint& j;
            ~Detach(){w.removeConstraint(&j);}
        } detach{d.world,angled};
        D6OWorld cfg{};
        OK(ext.get_world(e.key,&cfg,sizeof cfg));
        cfg.gravity={};cfg.position_iterations=100;cfg.velocity_iterations=1;
        if(mode)cfg.flags|=D6O_RESTART;
        OK(ext.configure(e.key,&cfg,sizeof cfg));
        D6OChange set{};
        set.version=D6X_ABI_V2;set.size=sizeof set;set.id=2;
        set.action=D6O_POSE;set.pose.p={.03f,.02f,0};set.pose.q.w=1;
        OK(ext.change(e.key,&set,sizeof set));
        D6InputV1 x{};
        OK(library.api.defaults(session,&x,sizeof x));
        auto other=e.motor;
        other.desc=x.desc;other.desc.axis[0].motion=D6_LOCKED;
        OK(ext.update(e.key,&other,sizeof other));
        other.id=12;other.options=0;
        for(auto& f:other.desc.frame)f.q={0,0,std::sin(.4f),std::cos(.4f)};
        OK(ext.add_joint(e.key,&other,sizeof other));
        d.advance();e.advance();
        compareBody(e.key,2,d.body,d.ctx);
        compareMotor(e.key,*d.joint,false);
        if(!mode){
            residual=d.body.getLinearVelocity().length();
            CHECK(residual>1e-3f);
            moved=d.body.getCenterOfMassPosition();
            CHECK(moved!=original);
        }else{
            CHECK(d.body.getLinearVelocity().isZero());
            CHECK(moved==d.body.getCenterOfMassPosition());
        }
        e.close();++samples;
    }
    std::printf("PASS two nonorthogonal locks, velocity residual continued=%.9g restarted=0, identical integration\n",
                double(residual));
}

void run(Scene s,const char* name){
    label=name;frame=0;
    const unsigned initial=fields,previous=seeds,previousV=velocitySeeds;
    Direct direct(s);
    External loaded;
    loaded.init(s);
    unsigned contacts=0;
    for(frame=1;frame<=steps;++frame){
        direct.advance();loaded.advance();
        CHECK(direct.ctx.completedFeedbackSubsteps==loaded.stats.total);
        CHECK(direct.ctx.positionPhases==unsigned(frame) && direct.ctx.velocityPhases==unsigned(frame));
        compareBody(loaded.key,2,direct.body,direct.ctx);
        compareMotor(loaded.key,*direct.joint,useCache(s));
        if(direct.point){
            compareBody(loaded.key,3,direct.other,direct.ctx);
            comparePoint(loaded.key,*direct.point);
        }
        if(s==Contact){
            CHECK(unsigned(direct.dispatcher.getNumManifolds())==loaded.stats.manifolds);
            contacts+=loaded.stats.contacts;
        }
        ++samples;
    }
    if(s==Contact)CHECK(contacts>0);
    if(s==Warm || s==Restart)CHECK(seeds>previous);
    if(s==Restart)CHECK(velocitySeeds>previousV);
    if(s==Warm)CHECK(velocitySeeds==previousV);
    loaded.close();
    std::printf("PASS %-10s steps=%d FP32_fields_checked=%u position_nonzero_seeds=%u velocity_nonzero_seeds=%u contacts=%u\n",
                label,steps,fields-initial,seeds-previous,velocitySeeds-previousV,contacts);
}
} // namespace
int main(int argc,char** argv){
    if(argc!=3)return 2;
    try{
        OK(d6x_library_open(&library,argv[1]));
        OK(library.api.open(argv[2],uint32_t(std::strlen(argv[2])),&module));
        OK(library.api.acquire(module,D6X_ADVANCED,&session));
        OK(library.api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof ext,&ext));
        CHECK(ext.scalar_bytes==4 && ext.result_bytes==sizeof(D6OResult));
        run(Cold,"cold");run(Warm,"warm");run(Restart,"restart");run(Stored,"stored");
        run(Scaled,"scaled");run(Sort,"sort");run(Hard,"hard");run(Slerp,"slerp");
        run(Wrapped,"wrapped");run(Contact,"contact");
        restartWitness();
        OK(library.api.release(session));session=0;
        OK(library.api.close(module));module=0;
        OK(d6x_library_close(&library));
        std::printf("PASS original/extension single-thread FP32 steps=%u identical_fields=%u\n",samples,fields);
        return 0;
    }catch(const std::exception& e){
        std::fprintf(stderr,"FAIL %s frame %d: %s\n",label,frame,e.what());
        if(session)library.api.release(session);
        if(module)library.api.close(module);
        if(library.mapping)d6x_library_close(&library);
        return 1;
    }
}
