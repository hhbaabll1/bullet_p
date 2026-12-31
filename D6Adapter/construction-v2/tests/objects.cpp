// Step 6. Exercise the public V2 object path, including the real host COM
// notification. Compare captured inputs to the public raw provider and prove
// rejected edits leave the previous successful sample and diagnostics intact.
#include <d6x/host.hpp>
#include <d6b/host.h>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using H=D6XHandle;
D6XApiV2 api{};
D6XHostV2 host{};
D6BHostV2 ext{};
H module=0,session=0;
unsigned route=0,variant=0,previews=0,committed=0,rejected=0;
const btVector3 origin(0,0,0),ones(1,1,1);
const D6XStepV2 step{D6X_ABI_V2,sizeof(D6XStepV2),1,0,1./128};
#define REQUIRE(x) do { if(!(x)) throw std::runtime_error(std::string(#x)+" at "+std::to_string(__LINE__)); } while(0)
#define OK(x) do { const D6Status value=(x); if(value!=D6_OK) throw std::runtime_error(std::string(#x)+" status "+std::to_string(value)+" at "+std::to_string(__LINE__)); } while(0)
template<class T> bool same(const T& a,const T& b){return std::memcmp(&a,&b,sizeof(T))==0;}
void closeVec(D6Vec3 a,const btVector3& b){
    REQUIRE((btVector3(a.x,a.y,a.z)-b).length()<btScalar(4e-6));
}
void closePose(const D6Pose& a,const btTransform& b) {
    closeVec(a.p,b.getOrigin());
    const auto& q=a.q;
    const btQuaternion actual(q.x,q.y,q.z,q.w);
    REQUIRE(btFabs(actual.length2()-1)<btScalar(4e-6));
    const btMatrix3x3 basis(actual);
    for(int i=0;i<3;++i) REQUIRE((basis[i]-b.getBasis()[i]).length()<btScalar(4e-6));
}
struct World {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape shape{.1f};
    btRigidBody a{1,nullptr,&shape,ones},b{1,nullptr,&shape,ones},
                c{1,nullptr,&shape,ones},other{1,nullptr,&shape,ones};
    btPoint2PointConstraint point{a,b,origin,origin};
    btPhysXFixedConstraint fixed{a,c,btTransform::getIdentity(),btTransform::getIdentity()};
    d6x::World sim{&dispatcher,&broad,&config};
    H w=0,body=0,next=0,j=0;
    const bool p=route!=D6X_ROUTE_2,f=route!=D6X_ROUTE_1;
    const bool tgs=route==D6X_ROUTE_2||route==D6X_ROUTE_3B;
    bool connected=false;
    World(){
        OK(sim.bind(w));
        OK(sim.enablePgsCache());
        sim.setGravity(origin);sim.setTgsIterations(2,1);
        auto& solver=sim.getSolverInfo();
        solver.m_numIterations=3;
        solver.m_solverMode|=SOLVER_USE_WARMSTARTING;
        solver.m_solverMode&=~SOLVER_RANDMIZE_ORDER;
        solver.m_warmstartingFactor=1;
        for(auto* rb:{&a,&b,&c,&other})rb->setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(&a,1,0);sim.addRigidBody(&other,1,0);
        OK(sim.track(a,body));OK(sim.track(other,next));
    }
    void connect(){
        if(p){sim.addRigidBody(&b,1,0);OK(d6::addBulletPGS(sim,point,true));}
        if(f){sim.addRigidBody(&c,1,0);OK(d6::addPhysXTGS(sim,fixed,true));}
        connected=true;
    }
    ~World(){
        if(j)host.destroy(w,j);
        if(connected&&p)sim.removeConstraint(&point);
        if(connected&&f)sim.removeConstraint(&fixed);
        for(auto* rb:{&a,&b,&c,&other})if(rb->isInWorld())sim.removeRigidBody(rb);
        sim.unbind();
    }
    D6XJointV2 get() const {
        D6XJointV2 d{};OK(host.get(w,j,&d,sizeof d));return d;
    }
    D6XJointInfoV2 info() const {
        D6XJointInfoV2 i{};OK(host.info(w,j,&i,sizeof i));return i;
    }
    D6Pose frame(uint32_t space) const{
        D6Pose x{};OK(host.frame(w,j,1,space,&x,sizeof x));return x;
    }
    void noSample(D6Status expected) const{
        D6BSampleV2 x{}; x.id=7654;x.revision=127;x.batch.count=13;
        const auto original=x;
        REQUIRE(ext.sample(w,j,D6X_LAST_BATCH,&x,sizeof x)==expected);
        REQUIRE(same(x,original));
    }
    D6BSampleV2 inspect(uint32_t which) const{
        const auto before=info();
        D6BSampleV2 x{};OK(ext.sample(w,j,which,&x,sizeof x));
        REQUIRE(x.id==before.id&&x.revision==before.revision);
        D6BatchV1 ordinary{},direct{};
        OK(host.rows(w,j,which,&ordinary,sizeof ordinary,D6PREP_MAX_ROWS));
        OK(api.prepare(session,&x.input,sizeof x.input,&direct,sizeof direct,D6PREP_MAX_ROWS));
        REQUIRE(same(ordinary,x.batch)&&same(direct,x.batch));
        REQUIRE(same(before,info()));
        if(which==D6X_PREVIEW)++previews;
        return x;
    }
    D6BSampleV2 advance(bool mixed=true) {
        const auto before=info();
        const auto peek=inspect(D6X_PREVIEW);
        OK(host.step(w,&step,sizeof step));
        const auto current=info();
        REQUIRE(current.prepare_calls==before.prepare_calls+1 && current.completed==before.completed+1);
        REQUIRE(current.batch_valid && current.feedback_valid && current.revision==before.revision);
        const auto solved=inspect(D6X_LAST_BATCH);
        REQUIRE(same(peek.input,solved.input)&&same(peek.batch,solved.batch));
        REQUIRE(solved.batch.count==1 && solved.batch.rows[0].axis==0 && solved.batch.rows[0].kind==D6_ROW_DRIVE);
        D6PolicyPlanV1 plan{};
        OK(host.plan(w,j,&plan,sizeof plan));
        REQUIRE(same(plan.source,solved.batch)&&plan.origin[0]==0);
        if(mixed){
            REQUIRE(sim.getTgsPreparedRowCount()==int(6*f+tgs));
            REQUIRE(sim.getBulletPreparedJointRowCount()==(f?3*int(p)+int(!tgs):0));
            REQUIRE(sim.getInterleavedIterationCount()==(p&&f?3:0));
        }
        ++committed;
        return solved;
    }
};
// No changes to parameters, diagnostics, previous input/rows, prepared plan,
// captured history, public host registration, endpoint or actual route.
struct Snapshot {
    D6XJointV2 desc{};
    D6XJointInfoV2 info{};
    D6BSampleV2 previous{};
    D6PolicyPlanV1 plan{};
    D6CacheV1 cache[2]{};
    D6Status admission[2]{};
    btTypedConstraint* owner;
    btRigidBody* endpoint;
    int backend,count;
    explicit Snapshot(World& s):desc(s.get()),info(s.info()),previous(s.inspect(D6X_LAST_BATCH)),
        owner(s.sim.getConstraint(0)),endpoint(&owner->getRigidBodyB()),
        backend(s.sim.getConstraintBackend(owner)),count(s.sim.getNumConstraints()){
        OK(host.plan(s.w,s.j,&plan,sizeof plan));
        admission[0]=host.impulses(s.w,s.j,D6X_READ_SNAPSHOT,&cache[0],sizeof cache[0]);
        admission[1]=host.impulses(s.w,s.j,D6X_READ_REUSABLE,&cache[1],sizeof cache[1]);
        REQUIRE((admission[0]==D6_OK)==!s.tgs && (admission[1]==D6_OK)==!s.f);
    }
    void unchanged(World& s) const{
        const Snapshot b(s);
        REQUIRE(same(desc,b.desc)&&same(info,b.info)&&same(previous.input,b.previous.input));
        REQUIRE(same(previous.batch,b.previous.batch)&&same(plan,b.plan));
        REQUIRE(same(admission,b.admission)&&same(cache,b.cache));
        REQUIRE(b.owner==owner && b.endpoint==endpoint && b.backend==backend && b.count==count);
        ++rejected;
    }
};
constexpr unsigned failures=16;
void corrupt(D6XJointV2& d,unsigned k){
    const float nan=std::numeric_limits<float>::quiet_NaN();
    const float inf=std::numeric_limits<float>::infinity();
    switch(k){
    case 0:d.version=0;break;
    case 1:d.size-=1;break;
    case 2:d.reserved=1;break;
    case 3:d.backend=0;break;
    case 4:d.frame_space[1]=9;break;
    case 5:d.desc.axis[0].motion=7;break;
    case 6:d.desc.angular_config=19;break;
    case 7:d.desc.angular_locked=d.desc.angular_limited=1;break;
    case 8:d.desc.axis[0].target_velocity=nan;break;
    case 9:d.desc.frame[1].q={0,0,0,0};break;
    case 10:d.desc.axis[0].motion=D6_LIMITED;d.desc.axis[0].lower=3;d.desc.axis[0].upper=-2;break;
    case 11:d.desc.mass_scale.linear1=-1;break;
    case 12:d.desc.mass_scale.angular1=inf;break;
    case 13:d.actor_in_com[0].p.x=1;break; // World may not carry an actor offset.
    case 14:d.desc.axis[0].drive.output_force=2;break;
    case 15:d.desc.axis[0].drive.stiffness=-1;break;
    default:REQUIRE(false);
    }
}
void atomicity(World& s){
    const Snapshot old(s);
    for(variant=0;variant<failures;++variant){
        auto d=old.desc;d.backend=s.tgs?D6X_PGS:D6X_TGS;
        corrupt(d,variant);
        REQUIRE(host.update(s.w,s.j,&d,sizeof d)!=D6_OK);
        old.unchanged(s);
    }
    for(variant=0;variant<6;++variant){
        auto d=old.desc;
        d.bodies[1]=s.next;
        switch(variant){
        case 0:d.id+=1;break;
        case 1:d.bodies[0]=s.next;break;
        case 2:d.bodies[1]=UINT64_MAX;break;
        case 3:d.desc.axis[0].target_velocity=7;break;
        case 4:d.actor_in_com[1].q={0,0,0,0};break;
        case 5:d.actor_in_com[1].p.x=std::numeric_limits<float>::infinity();break;
        }
        REQUIRE(host.rebind(s.w,s.j,&d,sizeof d)!=D6_OK);
        old.unchanged(s);
    }
    H untouched=0;
    REQUIRE(host.create(session,s.w,&old.desc,sizeof old.desc,&untouched)==D6X_DUPLICATE_ID);
    REQUIRE(!untouched);old.unchanged(s);
}
void exercise(){
    World s;
    D6InputV1 v{};OK(api.defaults(session,&v,sizeof v));
    D6XJointV2 d{};
    d.version=D6X_ABI_V2;d.size=sizeof d;d.id=(UINT64_C(1)<<42)+route;
    d.backend=s.tgs?D6X_TGS:D6X_PGS;d.bodies[1]=s.body;
    d.actor_in_com[0]=d.actor_in_com[1]=d6::identityPose();
    d.frame_space[0]=d.frame_space[1]=D6X_FRAME_WORLD;
    d.desc=v.desc;d.desc.frame[1].p.x=.25f;
    d.desc.axis[0].drive={0,128,8,0,1};d.desc.axis[0].target_velocity=8;
    d.desc.limits_are_forces=1;
    for(variant=0;variant<failures;++variant){
        auto bad=d;corrupt(bad,variant);
        REQUIRE(host.create(session,s.w,&bad,sizeof bad,&s.j)!=D6_OK);
        REQUIRE(s.j==0 && s.sim.getNumConstraints()==0);++rejected;
    }
    OK(host.create(session,s.w,&d,sizeof d,&s.j));
    s.noSample(D6X_NO_SAMPLE);
    s.connect();
    const auto placed=s.get();
    REQUIRE(placed.frame_space[1]==D6X_FRAME_ACTOR && placed.frame_space[0]==D6X_FRAME_WORLD);
    REQUIRE(placed.id==d.id && placed.backend==d.backend);
    const btTransform local(btQuaternion::getIdentity(),btVector3(.25,0,0));
    closePose(s.frame(D6X_FRAME_ACTOR),local);
    s.advance();atomicity(s);
    const auto old=s.get();const auto before=s.info();
    // A real host notification, not a setter on a saved copy of the descriptor.
    const btTransform offset(btQuaternion(btVector3(0,0,1),SIMD_HALF_PI),btVector3(.125,.125,0));
    REQUIRE(s.sim.getConstraintLifecycle().notifyComShift(s.a,offset).isOk());
    const auto after=s.info();
    REQUIRE(after.revision>before.revision && !after.batch_valid && !after.feedback_valid);
    s.noSample(D6X_NO_SAMPLE);
    auto actual=s.get();
    closePose(actual.actor_in_com[1],offset);
    closePose(s.frame(D6X_FRAME_ACTOR),local);
    closePose(s.frame(D6X_FRAME_COM),offset*local);
    const btTransform world=s.a.getCenterOfMassTransform()*offset*local;
    closePose(s.frame(D6X_FRAME_WORLD),world);
    const auto projected=s.inspect(D6X_PREVIEW);
    closePose(projected.input.desc.frame[1],offset*local);
    closeVec(projected.batch.anchor[1],world.getOrigin());
    REQUIRE(host.update(s.w,s.j,&old,sizeof old)!=D6_OK);
    REQUIRE(same(s.get(),actual)&&same(s.info(),after));++rejected;
    actual.desc.axis[0].target_velocity=-8;
    OK(host.update(s.w,s.j,&actual,sizeof actual));
    REQUIRE(same(s.get(),actual));
    const auto solved=s.advance();
    closePose(solved.input.desc.frame[1],offset*local);
    closeVec(solved.batch.anchor[1],world.getOrigin());
    REQUIRE(solved.input.desc.axis[0].target_velocity==-8);
    atomicity(s);
    auto next=s.get();next.bodies[1]=s.next;
    OK(host.rebind(s.w,s.j,&next,sizeof next));
    REQUIRE(same(s.get(),next));
    REQUIRE(&s.sim.getConstraint(0)->getRigidBodyB()==&s.other);
    s.noSample(D6X_NO_SAMPLE);
    closePose(s.advance(false).input.desc.frame[1],offset*local);
    OK(host.destroy(s.w,s.j));s.noSample(D6X_STALE);s.j=0;
    std::printf("PASS route=%u external=%s P2P=%d Fixed=%d COM-shift update rebind raw-pairs\n",
                route,s.tgs?"TGS":"PGS",int(s.p),int(s.f));
}
}
int main(int argc,char** argv) try {
    REQUIRE(argc==2);
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],uint32_t(std::strlen(argv[1])),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6B_EXT_HOST,D6X_ABI_V2,sizeof ext,&ext));
    for(route=D6X_ROUTE_1;route<=D6X_ROUTE_3B;++route)exercise();
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    std::printf("PASS V2 objects bytes=%zu previews=%u physical_steps=%u rejected=%u\n",
                sizeof(btScalar),previews,committed,rejected);
    return 0;
} catch(const std::exception& e){
    std::fprintf(stderr,"objects route=%u variant=%u %s\n",route,variant,e.what());
    return 1;
}
