// Consumer-only test. No original or host Bullet headers or symbols.
#include <d6x/original.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <stdexcept>

namespace {
constexpr auto abi=D6X_ABI_V2;
constexpr float dt=1.f/128;
constexpr uint64_t bodyID=17, driveID=53;
unsigned checks=0;
void check(bool ok,const char* what,int line) {
    ++checks;
    if(!ok) {
        std::fprintf(stderr,"lifecycle.cpp:%d: %s\n",line,what);
        throw std::runtime_error("assertion failed");
    }
}
void status(D6Status rc,D6Status expected,const char* expr,int line) {
    if(rc!=expected) std::fprintf(stderr,"actual status %d, expected %d\n",int(rc),int(expected));
    check(rc==expected,expr,line);
}
#define CHECK(expr) check(bool(expr),#expr,__LINE__)
#define RC(expr,expected) status((expr),(expected),#expr,__LINE__)
#define OK(expr) RC(expr,D6_OK)
void rejected(D6Status rc) {
    if(rc!=D6_SOURCE_REJECTED && rc!=D6_INVALID)
        std::fprintf(stderr,"expected original rejection, actual status %d\n",int(rc));
    CHECK(rc==D6_SOURCE_REJECTED || rc==D6_INVALID);
}

struct Test {
    D6XApiV2 api{};
    D6XOriginalV2 ext{};
    D6XHandle module=0,session=0,a=0,b=0;
    D6OWorld world{};
    D6OBody body{};
    D6OJoint motor{};
    const D6OStep input{abi,sizeof(D6OStep),dt,dt,1,0};

    ~Test() {
        if(b) ext.destroy(b);
        if(a) ext.destroy(a);
        if(session) api.release(session);
        if(module) api.close(module);
    }
    void open(const char* provider) {
        RC(d6x_query(D6PREP_ABI_V1,sizeof api,&api),D6_ABI_MISMATCH);
        RC(d6x_query(abi,sizeof api-1,&api),D6_BUFFER_SIZE);
        OK(d6x_query(abi,sizeof api,&api));
        CHECK(api.version==abi && api.size==sizeof api && api.host_scalar_bytes==0);
        OK(api.open(provider,uint32_t(std::strlen(provider)),&module));
        OK(api.acquire(module,D6X_ADVANCED,&session));
        const uint64_t required=D6X_ORIGINAL_SOLVE|D6X_TWO_PHASE|D6X_RESTART|D6X_STORED_DELTA|
            D6X_STEP_ROLLBACK|D6X_PREPARED_ROWS|D6X_SNAPSHOT|D6X_FEEDBACK;
        D6XRequestV2 req{abi,sizeof req,D6X_ROUTE_ORIGINAL,0,required,{0,0}};
        D6XCapabilitiesV2 caps{};
        OK(api.capabilities(session,&req,sizeof req,&caps,sizeof caps));
        CHECK(caps.version==abi && caps.size==sizeof caps && caps.route==req.route);
        CHECK(caps.backend==D6X_PGS && caps.host_scalar_bytes==0 && caps.source_scalar_bytes==4);
        CHECK((caps.available&required)==required && !(caps.available&D6X_TGS_WARM));
        CHECK(!std::strcmp(caps.revision,D6X_REVISION));
        req.required|=D6X_TGS_WARM;
        RC(api.capabilities(session,&req,sizeof req,&caps,sizeof caps),D6_UNSUPPORTED);
        req.host_scalar_bytes=8;
        RC(api.capabilities(session,&req,sizeof req,&caps,sizeof caps),D6_ABI_MISMATCH);
        ext.version=123;
        RC(api.extension(session,D6X_EXT_ORIGINAL,D6PREP_ABI_V1,sizeof ext,&ext),D6_ABI_MISMATCH);
        RC(api.extension(session,D6X_EXT_ORIGINAL,abi,sizeof ext-1,&ext),D6_BUFFER_SIZE);
        CHECK(ext.version==123);
        OK(api.extension(session,D6X_EXT_ORIGINAL,abi,sizeof ext,&ext));
        CHECK(ext.version==abi && ext.size==sizeof ext && ext.scalar_bytes==sizeof(float));
        CHECK(ext.world_bytes==sizeof world && ext.body_bytes==sizeof body && ext.joint_bytes==sizeof motor);
        CHECK(ext.state_bytes==sizeof(D6OState) && ext.result_bytes==sizeof(D6OResult));
        CHECK(ext.stats_bytes==sizeof(D6OStats) && ext.step_bytes==sizeof input);
        CHECK(ext.change_bytes==sizeof(D6OChange) && ext.conveyor_bytes==sizeof(D6OConveyor));
        OK(ext.defaults(&world,sizeof world,&body,sizeof body,&motor,sizeof motor));
        CHECK(world.version==abi && body.version==abi && motor.version==abi);
        world.flags=D6O_ISLANDS;
        body.id=bodyID;
        motor.id=driveID;
        motor.kind=D6O_D6;
        motor.bodies[0]=0;
        motor.bodies[1]=bodyID;
        motor.options=D6O_SNAPSHOT|D6O_FEEDBACK|D6O_CACHE;
        motor.desc.axis[0].drive={0,128,8,0,1};
        motor.desc.axis[0].target_velocity=10;
        motor.desc.limits_are_forces=1;
    }
    D6OResult read(D6XHandle which) {
        D6OResult out{};
        OK(ext.result(which,driveID,&out,sizeof out));
        CHECK(out.version==abi && out.size==sizeof out && out.id==driveID && out.kind==D6O_D6);
        return out;
    }
    D6OStats step(D6XHandle which) {
        D6OStats stats{};
        OK(ext.step(which,&input,sizeof input,&stats,sizeof stats));
        CHECK(stats.requested==1 && stats.completed==1 && stats.version==abi);
        return stats;
    }
    void create() {
        auto wrong=world;
        wrong.version=D6PREP_ABI_V1;
        D6XHandle untouched=123;
        RC(ext.create(session,&wrong,sizeof wrong,&untouched),D6_ABI_MISMATCH);
        RC(ext.create(session,&world,sizeof world-1,&untouched),D6_BUFFER_SIZE);
        CHECK(untouched==123);
        OK(ext.create(session,&world,sizeof world,&a));
        OK(ext.create(session,&world,sizeof world,&b));
        CHECK(a && b && a!=b);
        auto policy=world;
        policy.flags|=1u<<31;
        RC(ext.configure(a,&policy,sizeof policy),D6_INVALID);
        OK(ext.get_world(a,&policy,sizeof policy));
        CHECK(policy.flags==world.flags);
        policy.position_iterations+=2;
        OK(ext.configure(a,&policy,sizeof policy));
        D6OWorld isolated{};
        OK(ext.get_world(b,&isolated,sizeof isolated));
        CHECK(isolated.position_iterations==world.position_iterations);
        RC(api.release(session),D6_BUSY);
        RC(api.close(module),D6_BUSY);
        RC(api.can_unload(),D6_BUSY);
        // An ID is local to the worker world. Reuse in the other world is valid.
        for(D6XHandle w : {a,b}) {
            auto bad=body;
            bad.version=D6PREP_ABI_V1;
            RC(ext.add_body(w,&bad,sizeof bad),D6_ABI_MISMATCH);
            RC(ext.add_body(w,&body,sizeof body-1),D6_BUFFER_SIZE);
            OK(ext.add_body(w,&body,sizeof body));
            RC(ext.add_body(w,&body,sizeof body),D6X_DUPLICATE_ID);
            OK(ext.add_joint(w,&motor,sizeof motor));
            RC(ext.add_joint(w,&motor,sizeof motor),D6X_DUPLICATE_ID);
            RC(ext.remove_body(w,bodyID),D6_BUSY);
        }
        D6OResult out{};
        out.id=888;
        RC(ext.result(a,driveID,&out,sizeof out-1),D6_BUFFER_SIZE);
        CHECK(out.id==888);
        D6OStats stats{};
        stats.total=999;
        RC(ext.step(a,&input,sizeof input,&stats,sizeof stats-1),D6_BUFFER_SIZE);
        CHECK(stats.total==999);
        CHECK(step(a).total==1);
        auto r=read(a);
        CHECK(r.rows_valid && r.count==1 && r.source_count==1 && r.source[0].kind==D6_ROW_DRIVE);
        CHECK(r.feedback_valid && r.cache_valid && r.snapshot_valid && r.snapshot_substep==1);
        CHECK(std::fabs(std::fabs(r.feedback.force.x)-8.f)<1e-5f);
        CHECK(!read(b).snapshot_valid);
        D6OState other{};
        OK(ext.state(b,bodyID,&other,sizeof other));
        CHECK(other.linear.x==0 && other.pose.p.x==0);
        CHECK(step(b).total==1);
        CHECK(read(b).feedback.force.x==r.feedback.force.x);
        const auto old=b;
        OK(ext.destroy(b));
        b=0;
        RC(ext.state(old,bodyID,&other,sizeof other),D6X_STALE);
        RC(ext.destroy(old),D6X_STALE);
        RC(api.release(session),D6_BUSY);
        CHECK(read(a).snapshot_substep==1);
    }
    void updateAndControl() {
        auto saved=read(a);
        auto bad=motor;
        bad.desc.frame[1].q={0,0,0,0};
        rejected(ext.update(a,&bad,sizeof bad));
        CHECK(read(a).revision==saved.revision && read(a).snapshot_valid);
        OK(ext.update(a,&motor,sizeof motor));
        CHECK(read(a).revision==saved.revision && read(a).cache_valid);
        motor.desc.axis[0].target_velocity=-10;
        OK(ext.update(a,&motor,sizeof motor));
        D6OJoint actual{};
        OK(ext.get_joint(a,driveID,&actual,sizeof actual));
        CHECK(actual.desc.axis[0].target_velocity==-10 && actual.options==motor.options);
        auto r=read(a);
        CHECK(r.revision>saved.revision && !r.feedback_valid && !r.snapshot_valid && !r.cache_valid);
        step(a);
        CHECK(read(a).feedback.force.x*saved.feedback.force.x<0);
        OK(ext.control(a,driveID,D6O_DISABLE,nullptr,0));
        CHECK(!read(a).enabled && !read(a).snapshot_valid);
        OK(ext.control(a,driveID,D6O_ENABLE,nullptr,0));
        CHECK(read(a).enabled);

        motor.desc.extended_limits=1;
        OK(ext.update(a,&motor,sizeof motor));
        CHECK(!read(a).quaternion_valid);
        D6Quat pair[2]={{0,0,0,1},{0,0,0,-1}};
        const D6Quat mismatch[2]={{0,0,0,1},{1,0,0,0}};
        RC(ext.control(a,driveID,D6O_SET_QUAT,pair,1),D6_INVALID);
        rejected(ext.control(a,driveID,D6O_SET_QUAT,mismatch,2));
        CHECK(!read(a).quaternion_valid);
        OK(ext.control(a,driveID,D6O_SET_QUAT,pair,2));
        step(a);
        r=read(a);
        CHECK(r.quaternion_valid && r.quaternion[0].w==1 && r.quaternion[1].w==-1);
        OK(ext.control(a,driveID,D6O_CLEAR_QUAT,nullptr,0));
        CHECK(!read(a).quaternion_valid);
        motor.desc.extended_limits=0;
        motor.break_force=.5f;
        OK(ext.update(a,&motor,sizeof motor));
        const auto brokenAt=step(a).total;
        r=read(a);
        CHECK(r.broken && !r.enabled && r.event_valid && r.force_exceeded && !r.torque_exceeded);
        CHECK(r.event.substep==brokenAt && r.force_threshold==.5f && std::fabs(r.event.force.x)>.5f);
        CHECK(!r.snapshot_valid && !r.feedback_valid && !r.cache_valid);
        rejected(ext.control(a,driveID,D6O_ENABLE,nullptr,0));
        CHECK(read(a).event_valid);
        OK(ext.control(a,driveID,D6O_RESET_BREAK,nullptr,0));
        r=read(a);
        CHECK(!r.broken && !r.enabled && !r.event_valid);
        motor.break_force=std::numeric_limits<float>::max();
        OK(ext.update(a,&motor,sizeof motor));
        OK(ext.control(a,driveID,D6O_ENABLE,nullptr,0));
        step(a);
        r=read(a);
        CHECK(r.enabled && !r.broken && r.feedback_valid && r.snapshot_valid);

        // No drive and no locks or active limits produces a legitimate empty batch.
        auto freeJoint=motor;
        freeJoint.desc.axis[0].drive.damping=0;
        freeJoint.desc.axis[0].target_velocity=0;
        OK(ext.update(a,&freeJoint,sizeof freeJoint));
        step(a);
        r=read(a);
        CHECK(r.enabled && r.rows_valid && !r.source_count && !r.count && !r.broken);
        OK(ext.update(a,&motor,sizeof motor));
    }
    void rejectMixedGroup() {
        auto other=body;
        other.id=18;
        OK(ext.add_body(a,&other,sizeof other));
        auto p=motor;
        p.id=54;
        p.bodies[0]=bodyID;
        p.bodies[1]=other.id;
        p.kind=D6O_NATIVE_P2P;
        p.options=0;
        p.use_world_erp=1;
        p.damping=1;
        OK(ext.add_joint(a,&p,sizeof p));
        D6OStats stats{};
        rejected(ext.step(a,&input,sizeof input,&stats,sizeof stats));
        char message[512]{};
        OK(ext.last_error(a,message,sizeof message));
        CHECK(std::strstr(message,"mixed joint group")!=nullptr);
        OK(ext.remove_joint(a,p.id));
        RC(ext.remove_joint(a,p.id),D6X_NO_JOINT);
        step(a);
        CHECK(read(a).feedback_valid);
        p.kind=D6O_P2P;
        p.options=D6O_SNAPSHOT;
        OK(ext.add_joint(a,&p,sizeof p));
        step(a);
        D6OResult out{};
        OK(ext.result(a,p.id,&out,sizeof out));
        CHECK(out.p2p_valid && out.rows_valid && out.count==3 && out.p2p.dt==dt);
        CHECK(std::fabs(out.p2p.velocity_impulse.x)>0);
        OK(ext.remove_joint(a,p.id));
        // In a separate island, the paired Bullet may solve a native joint.
        auto third=other;
        third.id=19;third.linear.x=1;
        OK(ext.add_body(a,&third,sizeof third));
        p.kind=D6O_NATIVE_P2P;p.options=0;
        p.bodies[0]=other.id;p.bodies[1]=third.id;
        OK(ext.add_joint(a,&p,sizeof p));
        D6OState before{},after{};
        OK(ext.state(a,other.id,&before,sizeof before));
        step(a);
        OK(ext.state(a,other.id,&after,sizeof after));
        CHECK(read(a).feedback_valid && after.linear.x!=before.linear.x);
        OK(ext.remove_joint(a,p.id));
        OK(ext.remove_body(a,third.id));
        OK(ext.remove_body(a,other.id));
    }
    void close() {
        OK(ext.remove_joint(a,driveID));
        D6OResult r{};
        RC(ext.result(a,driveID,&r,sizeof r),D6X_NO_JOINT);
        OK(ext.remove_body(a,bodyID));
        OK(ext.destroy(a));
        a=0;
        OK(api.release(session));
        const auto old=session;
        session=0;
        RC(ext.create(old,&world,sizeof world,&a),D6X_STALE);
        OK(api.close(module));
        module=0;
        OK(api.can_unload());
    }
};
}

int main(int argc,char** argv) {
    if(argc!=2) return 2;
    try {
        Test test;
        test.open(argv[1]);
        test.create();
        test.updateAndControl();
        test.rejectMixedGroup();
        test.close();
        std::printf("PASS %u checks: ABI, leases, two worlds, updates, continuity, break/repair, zero rows, P2P rejection and retry\n",checks);
        return 0;
    } catch(const std::exception& e) {
        std::fprintf(stderr,"%s\n",e.what());
        return 1;
    }
}
