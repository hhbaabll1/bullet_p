// Restart in a freshly bound world with the same authored scene. Tokens
// deliberately differ. Never consume a partial import or a solver seed.
#include <d6l/host.h>
#include <d6b/host.h>
#include "world_fixture.hpp"
#include <fstream>
#include <thread>
namespace {
D6LHostV2 life{};
D6BHostV2 source{};
D6CHostV2 cache{};
D6THostV2 phases{};
std::string root;
const char* label="start";
unsigned records=0,declined=0;
D6XJointInfoV2 inspect(Case& f){
    D6XJointInfoV2 v{};OK(h.info(f.w,f.j,&v,sizeof v));return v;
}
uint32_t history(Case& f){
    uint32_t n=99;OK(life.history(f.w,f.j,nullptr,sizeof(D6LSampleV2),0,&n));return n;
}
void log(Case& f,const char* action){
    auto info=inspect(f);
    std::fprintf(out,"%u,%s,%llu,%u,%u,%llu,%.17g\n",info.backend,action,
        (unsigned long long)info.completed,info.broken,history(f),
        (unsigned long long)info.revision,double(f.body.getLinearVelocity().x()));
    ++records;
}
struct Scene:Case{
    btRigidBody second{1,nullptr,&shape,btVector3(1,1,1)};
    H other=0;
    Scene(unsigned mode){
        second.setFlags(0);second.setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(&second,1,0);OK(sim.track(second,other));
        d.backend=mode;d.id=UINT64_C(0x105050009);
        d.desc.axis[0].motion=D6_FREE;
        d.desc.axis[0].drive={0,128,4,0,1};d.desc.axis[0].target_velocity=16;
        d.desc.limits_are_forces=1;
        create();sim.setTgsIterations(2,1);
        D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,7,0};OK(cache.configure(w,j,&opt,sizeof opt));
        OK(life.protect(w,1));OK(life.capacity(w,j,3));
    }
    void finish(){
        auto token=j,world=w;
        OK(sim.untrack(other));sim.removeRigidBody(&second);close();
        CHECK(life.capacity(world,token,5)==D6X_STALE);
    }
    void advance(unsigned n=1){
        auto s=step;s.substeps=n;OK(h.step(w,&s,sizeof s));
    }
};
unsigned late=0;
void stopAfterSolve(btDynamicsWorld*,btScalar){
    ++late;throw std::runtime_error("reject before commit");
}
void replay(unsigned backend){
    label="save";
    Scene a(backend),b(backend);
    const auto file=root+"."+std::to_string(backend);
    CHECK(a.w!=b.w && a.j!=b.j && a.a!=b.a);
    a.advance(4);CHECK(history(a)==3);
    a.body.applyCentralForce(btVector3(2,0,0));a.body.applyTorque(btVector3(0,2,0));
    OK(life.save(a.w,file.c_str()));log(a,label);
    D6Status rc=0;
    std::thread worker([&](){rc=life.restore(b.w,file.c_str());});worker.join();
    CHECK(rc==D6X_STALE);++declined;
    OK(life.capacity(b.w,b.j,1));
    OK(life.restore(b.w,file.c_str()));
    auto x=inspect(b);
    CHECK(x.completed==4 && !x.batch_valid && !x.feedback_valid && history(b)==3);
    CHECK(a.body.getCenterOfMassTransform()==b.body.getCenterOfMassTransform());
    CHECK(a.body.getTotalForce()==b.body.getTotalForce() && a.body.getTotalTorque()==b.body.getTotalTorque());
    D6CReportV2 report{};CHECK(cache.report(b.w,b.j,&report,sizeof report)==D6X_NO_SAMPLE);
    OK(cache.clear(a.w,a.j));
    a.advance();b.advance();OK(cache.report(b.w,b.j,&report,sizeof report));
    CHECK(!report.nonzero_seed_rows && a.body.getCenterOfMassTransform()==b.body.getCenterOfMassTransform());
    CHECK(a.body.getLinearVelocity()==b.body.getLinearVelocity() && a.body.getAngularVelocity()==b.body.getAngularVelocity());
    D6LSampleV2 first[3]{},next[3]{};uint32_t n=0;
    OK(life.history(a.w,a.j,first,sizeof(*first),3,&n));CHECK(n==3);
    OK(life.history(b.w,b.j,next,sizeof(*next),3,&n));CHECK(n==3 && next[0].sequence==3);
    CHECK(!std::memcmp(first,next,sizeof first));
    log(b,"replay");
    label="invalid";
    std::ifstream in(file,std::ios::binary);
    std::string bytes((std::istreambuf_iterator<char>(in)),{});CHECK(bytes.size()>128);
    auto bad=file+".bad";
    auto refuse=[&](const char* filename){
        auto pos=b.body.getCenterOfMassPosition(),v=b.body.getLinearVelocity();
        auto prev=inspect(b);auto count=history(b);
        CHECK(life.restore(b.w,filename)!=D6_OK);++declined;
        auto after=inspect(b);
        CHECK(prev.completed==after.completed && prev.revision==after.revision &&
            prev.feedback_valid==after.feedback_valid && history(b)==count &&
            pos==b.body.getCenterOfMassPosition() && v==b.body.getLinearVelocity());
    };
    bytes.back()^=1;std::ofstream(bad,std::ios::binary).write(bytes.data(),bytes.size());refuse(bad.c_str());
    std::ofstream(bad,std::ios::binary).write(bytes.data(),bytes.size()/2);refuse(bad.c_str());
    b.second.setMassProps(2,btVector3(1,1,1));refuse(file.c_str());
    b.second.setMassProps(1,btVector3(1,1,1));
    auto opposite=backend==D6X_PGS?D6X_TGS:D6X_PGS;
    OK(h.reroute(b.w,b.j,opposite));refuse(file.c_str());
    CHECK(cache.report(b.w,b.j,&report,sizeof report)==D6X_NO_SAMPLE);
    b.advance();OK(cache.report(b.w,b.j,&report,sizeof report));CHECK(!report.nonzero_seed_rows);
    log(b,"rerouted");
    OK(h.reroute(b.w,b.j,backend));
    D6XJointV2 desc{};OK(h.get(b.w,b.j,&desc,sizeof desc));
    desc.bodies[1]=b.other;OK(h.rebind(b.w,b.j,&desc,sizeof desc));refuse(file.c_str());
    CHECK(!inspect(b).feedback_valid && cache.report(b.w,b.j,&report,sizeof report)==D6X_NO_SAMPLE);
    auto idle=b.body.getLinearVelocity();b.advance();
    CHECK(b.body.getLinearVelocity()==idle && b.second.getLinearVelocity().x()>0);
    log(b,"rebound");
    desc.bodies[1]=b.a;OK(h.rebind(b.w,b.j,&desc,sizeof desc));
    label="sleep";
    OK(h.control(b.w,b.j,D6X_SLEEP));CHECK(inspect(b).sleeping && !inspect(b).feedback_valid);
    auto rest=file+".sleep";
    OK(life.save(b.w,rest.c_str()));
    OK(h.control(b.w,b.j,D6X_WAKE));CHECK(!inspect(b).sleeping);
    OK(life.restore(b.w,rest.c_str()));CHECK(inspect(b).sleeping);log(b,"asleep");
    OK(h.control(b.w,b.j,D6X_WAKE));OK(h.control(b.w,b.j,D6X_DISABLE));
    const auto completed=inspect(b).completed;b.advance();
    CHECK(!inspect(b).enabled && inspect(b).completed==completed && !inspect(b).feedback_valid);
    OK(h.control(b.w,b.j,D6X_ENABLE));b.advance();CHECK(inspect(b).completed==completed+1);
    log(b,"active");
    label="fracture";
    OK(h.thresholds(b.w,b.j,1,1e6));
    const auto saved=inspect(b);
    const auto eventCount=b.sim.getConstraintLifecycle().getBreakEvents().size();
    b.sim.setInternalTickCallback(stopAfterSolve);
    CHECK(h.step(b.w,&step,sizeof step)!=D6_OK);
    b.sim.setInternalTickCallback(nullptr);
    CHECK(!inspect(b).broken && inspect(b).enabled && inspect(b).completed==saved.completed);
    CHECK(b.sim.getConstraintLifecycle().getBreakEvents().size()==eventCount);
    CHECK(history(b)==3);
    b.advance();
    CHECK(inspect(b).broken);
    auto broken=file+".broken";OK(life.save(b.w,broken.c_str()));
    OK(life.restore(a.w,broken.c_str()));CHECK(inspect(a).broken);
    OK(life.history(a.w,a.j,next,sizeof(*next),3,&n));CHECK(n && next[n-1].broken);
    log(a,"broken");
    OK(h.control(a.w,a.j,D6X_REPAIR));OK(h.thresholds(a.w,a.j,1e6,1e6));
    OK(h.control(a.w,a.j,D6X_ENABLE));a.advance();
    CHECK(!inspect(a).broken && inspect(a).feedback_valid);log(a,"repaired");
    a.finish();b.finish();
}
void signedFrames(unsigned backend){
    label="pair";Case a,b;
    for(auto* f:{&a,&b}){
        f->d.desc.extended_limits=1;f->d.backend=backend;
        OK(source.create_source(session,f->w,&f->d,sizeof f->d,&f->j));
    }
    D6BPairV2 pair{D6X_ABI_V2,sizeof pair,{{0,0,0,1},{0,0,0,-1}}};
    OK(source.set_pair(a.w,a.j,&pair,sizeof pair));OK(life.capacity(a.w,a.j,2));
    OK(h.step(a.w,&step,sizeof step));
    auto file=root+".signed"+std::to_string(backend);OK(life.save(a.w,file.c_str()));
    OK(life.restore(b.w,file.c_str()));
    D6BPairV2 got{};OK(source.get_pair(b.w,b.j,&got,sizeof got));
    CHECK(got.body[0].w==1 && got.body[1].w==-1 && history(b)==1);
    log(b,"signed");a.close();b.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"backend,case,completed,broken,history,revision,vx\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(d6l_query(D6L_ABI_V2,sizeof life,&life));
    OK(api.extension(session,D6B_EXT_HOST,D6X_ABI_V2,sizeof source,&source));
    D6LHostV2 untouched{};untouched.size=321;
    CHECK(d6l_query(0,sizeof life,&untouched)==D6_ABI_MISMATCH);
    CHECK(d6l_query(D6L_ABI_V2,sizeof life-1,&untouched)==D6_BUFFER_SIZE && untouched.size==321);
    root=argv[2];
    for(auto mode:{D6X_PGS,D6X_TGS}){replay(mode);signedFrames(mode);}
    CHECK(records==18 && declined==12 && late==2);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("LIFE RECOVERY PASS records=%u declined=%u\n",records,declined);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"recovery stage=%s records=%u %s\n",label,records,e.what());return 1;
}
