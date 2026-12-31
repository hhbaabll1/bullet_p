// D6Z lifecycle on double PGS with two explicit translation contracts.
// Z is unconstrained. Its displacement is below half an FP32 ULP at the initial
// coordinate but representable in the double host. X supplies nonzero P/V seeds.
#include <d6z/host.h>
#include <d6h/host.h>
#include <d6l/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <stdexcept>
#include <string>

namespace {
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" " #x);}while(0)
#define OK(x) do{const auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::to_string(__LINE__)+" " #x " rc="+std::to_string(rc_));}while(0)
using H=D6XHandle;
D6XApiV2 api{};
D6XHostV2 host{};
D6JHostV2 rows{};
D6WHostV2 warm{};
D6CHostV2 cache{};
D6LHostV2 life{};
D6HHostV2 old{};
D6THostV2 phase{};
D6VHostV2 motion{};
D6ZHostV2 spatial{};
unsigned mode=0;
H session=0;
FILE* csv=nullptr;
const char* label="open";
unsigned policy=0,records=0,restores=0,multi=0,rollbacks=0;
const btVector3 zero(0,0,0),one(1,1,1);
const double dt=1./128;
const D6TOptionsV2 options{D6T_ABI_V2,sizeof options,2,2,D6T_WARM|D6T_RESTART,0};
struct Scene {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    btSphereShape shape{.125f};
    btRigidBody body{1,nullptr,&shape,one};
    d6x::World sim{&dispatcher,&broad,&cfg};
    H w=0,id=0,j=0;
    D6VTraceV2 v{};
    Scene(){
        OK(sim.bind(w));sim.setGravity(zero);
        auto& si=sim.getSolverInfo();
        si.m_numIterations=4;si.m_solverMode=0;si.m_splitImpulse=false;
        si.m_leastSquaresResidualThreshold=-1;
        auto pose=btTransform::getIdentity();
        pose.setOrigin(btVector3(.03125,0,256));
        body.setCenterOfMassTransform(pose);body.setInterpolationWorldTransform(pose);
        body.setFlags(0);body.setActivationState(DISABLE_DEACTIVATION);
        body.setLinearVelocity(btVector3(.125,0,1./1024));
        sim.addRigidBody(&body,1,0);OK(sim.track(body,id));
        D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
        D6XJointV2 d{};
        d.version=D6X_ABI_V2;d.size=sizeof d;d.id=701;d.backend=D6X_PGS;
        d.desc=input.desc;d.desc.axis[0].motion=D6_LOCKED;d.desc.preprocessing=D6_PRE_LEGACY;
        d.bodies[1]=id;d.frame_space[0]=D6X_FRAME_WORLD;d.frame_space[1]=D6X_FRAME_COM;
        d.actor_in_com[0]=d.actor_in_com[1]=d6::identityPose();
        OK(rows.create(session,w,&d,sizeof d,0,policy,&j));
        // The transverse load changes the projected anchor basis across steps.
        D6COptionsV2 c{D6C_ABI_V2,sizeof c,D6C_SNAPSHOT|D6C_CACHE|D6C_APPLY,D6_REUSE_ALLOW_MOVING};
        OK(warm.configure(w,j,&c,sizeof c));OK(life.protect(w,1));OK(life.capacity(w,j,4));
    }
    void close(){
        OK(host.destroy(w,j));CHECK(motion.read(w,j,&v,sizeof v)==D6X_STALE);j=0;
        OK(sim.untrack(id));id=0;sim.removeRigidBody(&body);OK(sim.unbind());w=0;
    }
    ~Scene(){
        if(j)host.destroy(w,j);
        if(id)sim.untrack(id);
        if(body.isInWorld())sim.removeRigidBody(&body);
        if(w)sim.unbind();
    }
    D6XJointInfoV2 info(){
        D6XJointInfoV2 x{};OK(host.info(w,j,&x,sizeof x));return x;
    }
    void empty(){
        D6ZInfoV2 z{};CHECK(spatial.read(w,j,&z,sizeof z)==D6X_NO_SAMPLE);
        D6WTraceV2 c{};D6HTraceV2 h{};
        CHECK(motion.read(w,j,&v,sizeof v)==D6X_NO_SAMPLE);
        CHECK(old.read(w,j,&h,sizeof h)==D6X_NO_SAMPLE);
        CHECK(warm.read(w,j,&c,sizeof c)==D6X_NO_SAMPLE);
    }
    void advance(const char* name,bool seeded,unsigned n=1){
        label=name;
        D6XStepV2 tick{D6X_ABI_V2,sizeof tick,n,0,dt};
        const auto first=info().completed;
        const auto start=body.getCenterOfMassTransform();
        OK(spatial.step(w,&options,sizeof options,&tick,sizeof tick,mode));
        D6ZInfoV2 z{};OK(spatial.read(w,j,&z,sizeof z));
        CHECK(z.completed==first+n && z.order==0 && z.active_count==1 && z.mode==mode);
        CHECK(z.position_bytes==(mode==D6Z_GRID32?4u:8u));
        OK(motion.read(w,j,&v,sizeof v));
        D6HTraceV2 h{};D6TTraceV2 t{};D6WTraceV2 c{};
        OK(old.read(w,j,&h,sizeof h));OK(phase.read(w,j,&t,sizeof t));OK(warm.read(w,j,&c,sizeof c));
        auto& b=v.body[1];
        CHECK(v.version==D6V_ABI_V2 && v.size==sizeof v && v.paired.policy==policy);
        CHECK(b.valid && b.bytes==(policy==D6J_SOURCE32?4u:8u));
        CHECK(t.count==1 && t.completed==first+n && t.completed==info().completed);
        CHECK(t.completed==h.phase.completed && t.completed==v.paired.phase.completed);
        CHECK(t.rows[0].position_total==v.paired.phase.rows[0].position_total);
        CHECK(t.rows[0].velocity_total==v.paired.phase.rows[0].velocity_total);
        CHECK(t.position_seed_rows==unsigned(seeded) && t.velocity_seed_rows==unsigned(seeded));
        CHECK(t.position_seed_rows==c.position_seed_rows && t.velocity_seed_rows==c.velocity_seed_rows);
        CHECK(c.capture==D6_REUSE_READY && c.seed[0][0]==t.rows[0].position_initial && c.seed[1][0]==t.rows[0].velocity_initial);
        if(!seeded)CHECK(t.rows[0].position_initial==0 && t.rows[0].velocity_initial==0);
        const auto& end=body.getCenterOfMassTransform();
        for(int k=0;k<3;++k){
            if(n==1)CHECK(b.before[k]==start.getOrigin()[k]);
            CHECK(b.after[k]==end.getOrigin()[k]);
            CHECK(t.final_linear[1][k]==body.getLinearVelocity()[k]);
            CHECK(t.final_angular[1][k]==body.getAngularVelocity()[k]);
            for(int m=0;m<3;++m){
                if(n==1)CHECK(b.before[3+k*3+m]==start.getBasis()[k][m]);
                CHECK(b.after[3+k*3+m]==end.getBasis()[k][m]);
            }
        }
        std::fprintf(csv,"%zu,%u,%u,%s,%u,%llu,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
            sizeof(btScalar),policy,mode,label,n,(unsigned long long)t.completed,t.position_seed_rows,t.velocity_seed_rows,
            b.before[2],b.after[2],t.rows[0].position_initial,t.rows[0].velocity_initial,
            t.rows[0].position_total,t.rows[0].velocity_total);
        ++records;
    }
};

void compare(Scene& a,Scene& b){
    CHECK(a.info().completed==b.info().completed);
    CHECK(a.body.getCenterOfMassTransform()==b.body.getCenterOfMassTransform());
    CHECK(a.body.getLinearVelocity()==b.body.getLinearVelocity());
    CHECK(a.body.getAngularVelocity()==b.body.getAngularVelocity());
    CHECK(a.body.getTotalForce()==b.body.getTotalForce());
    CHECK(a.body.getTotalTorque()==b.body.getTotalTorque());
}
void abortStep(btDynamicsWorld*,btScalar){throw std::runtime_error("abort after integration");}
void run(const char* path,unsigned p){
    policy=p;label="create";
    Scene a,b;
    CHECK(a.w!=b.w && a.j!=b.j);
    a.empty();b.empty();
    a.advance("cold",false);
    CHECK(a.v.body[1].after[2]==(mode==D6Z_GRID32?256.:256.+1./131072));
    auto prev=a.v.paired.phase.rows[0];
    CHECK(prev.position_total!=0 && prev.velocity_total!=0 && prev.position_total!=prev.velocity_total);
    a.body.applyCentralForce(btVector3(4,0,0));
    a.advance("warm",true);
    CHECK(a.v.paired.phase.rows[0].position_initial==prev.position_total);
    CHECK(a.v.paired.phase.rows[0].velocity_initial==prev.velocity_total);
    label="save";
    auto file=std::string(path)+"."+std::to_string(p);
    a.body.applyCentralForce(btVector3(2,4,0));
    OK(life.save(a.w,file.c_str()));
    b.advance("pre-import",false);
    OK(life.restore(b.w,file.c_str()));++restores;
    b.empty();compare(a,b);
    CHECK(!b.info().batch_valid && !b.info().feedback_valid);
    OK(cache.clear(a.w,a.j));
    a.advance("reference",false);b.advance("import",false);compare(a,b);
    CHECK(b.body.getLinearVelocity().y()==btScalar(4*dt));
    a.advance("batch",true,3);
    for(unsigned i=0;i<3;++i)b.advance("split",true);
    compare(a,b);++multi;
    CHECK(a.v.paired.phase.rows[0].velocity_total==b.v.paired.phase.rows[0].velocity_total);
    for(int i=0;i<12;++i)CHECK(a.v.body[1].before[i]==b.v.body[1].before[i]);
    label="restore again";
    OK(life.restore(a.w,file.c_str()));++restores;a.empty();
    a.advance("replay cold",false);a.advance("replay batch",true,3);compare(a,b);
    label="disable";
    OK(host.control(a.w,a.j,D6X_DISABLE));a.empty();CHECK(!a.info().enabled);
    const auto disabled=a.info().completed;
    D6XStepV2 idle{D6X_ABI_V2,sizeof idle,1,0,dt};
    OK(host.step(a.w,&idle,sizeof idle));a.empty();CHECK(a.info().completed==disabled);
    OK(host.control(a.w,a.j,D6X_ENABLE));CHECK(a.info().enabled);
    a.advance("re-enabled",false);a.advance("re-enabled-warm",true);
    label="sleep";
    OK(host.control(a.w,a.j,D6X_SLEEP));a.empty();CHECK(a.info().sleeping);
    const auto sleeping=file+".sleep";
    OK(life.save(a.w,sleeping.c_str()));
    OK(host.control(a.w,a.j,D6X_WAKE));CHECK(!a.info().sleeping);
    OK(life.restore(a.w,sleeping.c_str()));++restores;a.empty();CHECK(a.info().sleeping);
    OK(host.control(a.w,a.j,D6X_WAKE));CHECK(!a.info().sleeping);
    a.advance("wake",false);a.advance("wake-warm",true);
    label="legacy";
    D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,dt};
    OK(old.step(a.w,&options,sizeof options,&tick,sizeof tick));
    CHECK(motion.read(a.w,a.j,&a.v,sizeof a.v)==D6X_NO_SAMPLE);
    D6HTraceV2 h{};OK(old.read(a.w,a.j,&h,sizeof h));
    CHECK(!h.phase.position_seed_rows && !h.phase.velocity_seed_rows);
    a.advance("legacy-return",false);a.advance("legacy-rewarm",true);
    label="rollback";
    const auto completed=a.info().completed;
    const auto saved=a.body.getCenterOfMassTransform();
    const auto velocity=a.body.getLinearVelocity();
    a.body.applyCentralForce(btVector3(3,5,0));
    a.sim.setInternalTickCallback(abortStep,nullptr,false);
    const auto rc=spatial.step(a.w,&options,sizeof options,&tick,sizeof tick,mode);
    a.sim.setInternalTickCallback(nullptr,nullptr,false);
    CHECK(rc!=D6_OK && a.info().completed==completed);
    CHECK(a.body.getCenterOfMassTransform()==saved && a.body.getLinearVelocity()==velocity);
    CHECK(a.body.getTotalForce()==btVector3(3,5,0));
    D6LStatsV2 stats{};OK(life.stats(a.w,&stats,sizeof stats));
    CHECK(stats.rolled_back>=1);++rollbacks;
    a.empty();a.advance("retry",false);
    CHECK(a.body.getLinearVelocity().y()==velocity.y()+btScalar(5*dt));
    const auto other=mode==D6Z_GRID32?D6Z_RELATIVE64:D6Z_GRID32;
    OK(spatial.step(a.w,&options,sizeof options,&tick,sizeof tick,other));
    D6ZInfoV2 z{};OK(spatial.read(a.w,a.j,&z,sizeof z));CHECK(z.mode==unsigned(other));
    OK(motion.read(a.w,a.j,&a.v,sizeof a.v));
    CHECK(!a.v.paired.phase.position_seed_rows && !a.v.paired.phase.velocity_seed_rows);
    a.advance("policy-return",false);a.advance("policy-warm",true);
    OK(motion.step(a.w,&options,sizeof options,&tick,sizeof tick));
    CHECK(spatial.read(a.w,a.j,&z,sizeof z)==D6X_NO_SAMPLE);
    a.advance("D6V-return",false);
    a.close();b.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==4);csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"width,policy,mode,case,substeps,completed,p_seed,v_seed,z_before,z_after,p0,v0,p1,v1\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
    OK(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof warm,&warm));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(api.extension(session,D6L_EXT_HOST,D6L_ABI_V2,sizeof life,&life));
    OK(api.extension(session,D6H_EXT_HOST,D6H_ABI_V2,sizeof old,&old));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phase,&phase));
    OK(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof motion,&motion));
    OK(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof spatial,&spatial));
    CHECK(spatial.scalar_bytes==sizeof(btScalar) && spatial.info_bytes==sizeof(D6ZInfoV2));
    {policy=D6J_SOURCE32; Scene a;
        D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,dt};
        CHECK(spatial.step(a.w,&options,sizeof options,&step,sizeof step,0)==D6_INVALID);
        for(unsigned k:{D6Z_GRID32,D6Z_RELATIVE64})
            CHECK(spatial.step(a.w,&options,sizeof options,&step,sizeof step,k)==D6_UNSUPPORTED);
        CHECK(!a.info().completed);a.empty();a.close();
    }
    if(sizeof(btScalar)==8)for(unsigned k:{D6Z_GRID32,D6Z_RELATIVE64}){
        mode=k;
        const auto prefix=std::string(argv[3])+"."+std::to_string(mode);
        run(prefix.c_str(),D6J_MIXED64);run(prefix.c_str(),D6J_HOST64);
    }
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(csv) && !std::fclose(csv));
    std::printf("FP10 STATE PASS host=%zu records=%u restores=%u multi=%u rollbacks=%u\n",
                sizeof(btScalar),records,restores,multi,rollbacks);return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"FP10 state policy=%u case=%s %s\n",policy,label,e.what());return 1;
}
