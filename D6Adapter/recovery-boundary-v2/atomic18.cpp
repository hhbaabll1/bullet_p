// This exercises the installed API. No access to internal images or TLS.
#define main prior_rollback
#include "rollback.cpp"
#undef main
#include <d6lr/host.h>
#include <fstream>
#include <algorithm>
namespace {
D6LRHostV2 guard{};
Rig* active=nullptr;
unsigned nth=0,attempted=0;
void stop18(btDynamicsWorld* world,btScalar){
    auto& f=*active;
    const auto n=world->getNumCollisionObjects();
    const auto m=f.sim.getNumConstraints();
    auto* drive=f.sim.getConstraint(0);
    f.sim.addRigidBody(&f.floor);
    f.sim.removeRigidBody(&f.body);
    f.sim.removeConstraint(drive);
    if(f.sim.getNumConstraints()!=m || world->getNumCollisionObjects()!=n ||
       f.sim.getConstraint(0)!=drive || f.floor.isInWorld() ||
       h.destroy(f.w,f.j)!=D6_BUSY || guard.protect(f.w,0)!=D6_BUSY ||
       h.control(f.w,f.j,D6X_DISABLE)!=D6_BUSY || life.capacity(f.w,f.j,0)!=D6_BUSY ||
       f.sim.untrack(f.a)!=D6_BUSY)throw std::runtime_error("topology access");
    if(++attempted==nth)throw std::runtime_error("commit barrier");
}
std::vector<D6LSampleV2> read18(H w,H j){
    uint32_t n=0;OK(life.history(w,j,nullptr,sizeof(D6LSampleV2),0,&n));
    std::vector<D6LSampleV2> v(n);
    OK(life.history(w,j,v.data(),sizeof(D6LSampleV2),n,&n));return v;
}
bool same18(std::vector<D6LSampleV2> a,std::vector<D6LSampleV2> b){
    return a.size()==b.size() && (a.empty() || !std::memcmp(a.data(),b.data(),sizeof(a[0])*a.size()));
}
D6Status advance(Rig& f,unsigned n){
    f.request.substeps=n;Rig::invoke(&f);return f.result;
}
void ring18(unsigned cap,unsigned at){
    stage="ring";Rig a(false),b(true);
    D6LRHostV2 spare{};uint32_t policy=55;
    CHECK(d6lr_query(1,sizeof spare,&spare)==D6_ABI_MISMATCH);
    CHECK(d6lr_query(D6LR_ABI_V2,1,&spare)==D6_BUFFER_SIZE);
    CHECK(d6r_protect(a.w,3)==D6_INVALID);OK(guard.mode(a.w,&policy));CHECK(policy==1);
    OK(guard.protect(a.w,2));OK(guard.mode(a.w,&policy));CHECK(policy==2);
    for(auto* v:{&a,&b}){OK(life.capacity(v->w,v->j,cap));OK(advance(*v,4));v->load();}
    const auto before=read18(a.w,a.j);
    CHECK(before.size()==cap && same18(before,read18(b.w,b.j)));
    // An admission error is not a failed step or a request to drop warm data.
    auto bad=step;bad.substeps=0;
    CHECK(h.step(a.w,&bad,sizeof bad)!=D6_OK);
    D6CReportV2 rep{};OK(cache.report(a.w,a.j,&rep,sizeof rep));
    if(paired()){
        a.body.setCcdMotionThreshold(.5f);
        CHECK(advance(a,2)==D6_UNSUPPORTED);
        a.body.setCcdMotionThreshold(0);
        OK(cache.report(a.w,a.j,&rep,sizeof rep));
    }
    stage="posttick";attempted=0;nth=at;active=&a;
    a.sim.setInternalTickCallback(stop18);
    auto rc=advance(a,6);
    a.sim.setInternalTickCallback(nullptr);active=nullptr;
    CHECK(rc!=D6_OK && attempted==at && !a.floor.isInWorld());
    CHECK(same18(before,read18(a.w,a.j)));
    D6LStatsV2 v{};OK(life.stats(a.w,&v,sizeof v));
    CHECK(v.committed==4 && v.rolled_back==at && !v.failed);
    CHECK(cache.report(a.w,a.j,&rep,sizeof rep)==D6X_NO_SAMPLE);
    Image(b.body).match(a.body);
    if(withPoint()){Image(b.b).match(a.b);CHECK(a.point.internalGetAppliedImpulse()==.375f);}
    if(withFixed())Image(b.c).match(a.c);
    OK(cache.clear(b.w,b.j));OK(advance(b,1));OK(advance(a,1));
    Image(b.body).match(a.body);
    CHECK(same18(read18(a.w,a.j),read18(b.w,b.j)));
    OK(cache.report(a.w,a.j,&rep,sizeof rep));CHECK(!rep.had_history && !rep.nonzero_seed_rows);
    OK(life.protect(a.w,1));OK(guard.mode(a.w,&policy));CHECK(policy==1);
    std::fprintf(out,"%s,%u,ring,%u,%u,%u,%u,1,1\n",names[mode],native,cap,at,attempted,unsigned(v.rolled_back));
    a.finish();b.finish();
}
struct Model:Case {
    btRigidBody b{2,nullptr,&shape,one},c{3,nullptr,&shape,one};
    btPoint2PointConstraint pt{body,b,zero,zero};
    btPhysXFixedConstraint fx{body,c,btTransform::getIdentity(),btTransform::getIdentity()};
    H hb=0,hc=0;
    explicit Model(bool reverse){
        sim.getSolverInfo().m_numIterations=6;sim.setTgsIterations(4,2);sim.setTgsNativeFloatArithmetic(native!=0);
        if(reverse){OK(sim.untrack(a));sim.removeRigidBody(&body);}
        auto extra=[&](btRigidBody& v,H& h0){
            v.setFlags(0);v.setActivationState(DISABLE_DEACTIVATION);
            sim.addRigidBody(&v,1,0);OK(sim.track(v,h0));
        };
        if(reverse){
            if(withFixed())extra(c,hc);
            if(withPoint())extra(b,hb);
            sim.addRigidBody(&body);OK(sim.track(body,a));d.bodies[1]=a;
            if(withFixed())OK(d6::addPhysXTGS(sim,fx,true));
            if(withPoint())OK(d6::addBulletPGS(sim,pt,true));
        }
        d.backend=paired()?D6X_PGS:D6X_TGS;
        d.desc.limits_are_forces=1;d.desc.axis[0].motion=D6_FREE;
        d.desc.axis[0].drive={0,128,8,0,1};d.desc.axis[0].target_velocity=16;
        create();
        if(!reverse){
            if(withPoint()){extra(b,hb);OK(d6::addBulletPGS(sim,pt,true));}
            if(withFixed()){extra(c,hc);OK(d6::addPhysXTGS(sim,fx,true));}
        }
        OK(life.capacity(w,j,2));OK(d6r_protect(w,2));
        D6COptionsV2 o{D6C_ABI_V2,sizeof o,7,0};OK(cache.configure(w,j,&o,sizeof o));
    }
    void tick(){
        D6TOptionsV2 o{D6T_ABI_V2,sizeof o,4,2,unsigned(D6T_NATIVE)|D6T_RESTART|D6T_WARM,0};
        if(mode==1)o.flags|=D6T_INTERLEAVED;
        if(paired())OK(phases.step(w,&o,sizeof o,&step,sizeof step));
        else OK(h.step(w,&step,sizeof step));
    }
    void release(){
        if(withFixed()){sim.removeConstraint(&fx);OK(sim.untrack(hc));sim.removeRigidBody(&c);}
        if(withPoint()){sim.removeConstraint(&pt);OK(sim.untrack(hb));sim.removeRigidBody(&b);}
        close();
    }
};
void mapped18(std::string path){
    stage="rebuild";Model a(false),b(true);
    a.tick();a.tick();a.tick();a.body.applyCentralForce(X*4);
    OK(life.save(a.w,path.c_str()));
    uint32_t n=unsigned(a.sim.getNumConstraints());CHECK(n>=2 && n<=3);
    uint32_t slots[3]={n-1,n-2,0},wrong[3]={0,0,0};
    auto restore=[&](const std::string& src,const uint32_t* v,const uint32_t* q){
        return guard.restore_mapped(b.w,src.c_str(),v,n,q,n);
    };
    CHECK(life.restore(b.w,path.c_str())!=D6_OK);
    CHECK(restore(path,wrong,slots)==D6_INVALID && restore(path,slots,wrong)==D6_INVALID);
    uint32_t linear[3]={0,1,2};
    CHECK(restore(path,linear,slots)!=D6_OK && restore(path,slots,linear)!=D6_OK);
    std::ifstream fin(path,std::ios::binary);std::string bytes((std::istreambuf_iterator<char>(fin)),{});
    CHECK(bytes.size()>60);bytes[8]^=1;
    std::ofstream(path+".other",std::ios::binary).write(bytes.data(),bytes.size());
    CHECK(restore(path+".other",slots,slots)!=D6_OK);
    CHECK(read18(b.w,b.j).empty() && b.body.getTotalForce()==zero);
    auto* motor=b.sim.getConstraint(n-1);
    OK(restore(path,slots,slots));CHECK(b.sim.getConstraint(0)==motor);
    Image(a.body).match(b.body);
    if(withPoint())Image(a.b).match(b.b);
    if(withFixed())Image(a.c).match(b.c);
    CHECK(same18(read18(a.w,a.j),read18(b.w,b.j)));
    D6CReportV2 r0{};CHECK(cache.report(b.w,b.j,&r0,sizeof r0)==D6X_NO_SAMPLE);
    OK(cache.clear(a.w,a.j));a.tick();b.tick();
    OK(cache.report(b.w,b.j,&r0,sizeof r0));CHECK(!r0.had_history && !r0.nonzero_seed_rows);
    CHECK(same18(read18(a.w,a.j),read18(b.w,b.j)));
    Image(a.body).match(b.body);
    if(withPoint())Image(a.b).match(b.b);
    if(withFixed())Image(a.c).match(b.c);
    std::fprintf(out,"%s,%u,rebuild,2,0,0,0,1,1\n",names[mode],native);
    a.release();b.release();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"route,native,case,cap,fail_at,callback_count,rolled_back,matched,cold\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(d6l_query(D6L_ABI_V2,sizeof life,&life));
    OK(d6lr_query(D6LR_ABI_V2,sizeof guard,&guard));
    for(mode=0;mode<4;++mode)for(native=0;native<2;++native){
        for(auto cap:{0u,1u,2u,3u})for(auto at:{1u,3u,6u})ring18(cap,at);
        mapped18(std::string(argv[2])+"."+names[mode]+"."+std::to_string(native));
    }
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::puts("ATOMIC PASS rings=96 reordered=8");
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"rollback mode=%u native=%u stage=%s records=%u %s\n",mode,native,stage,records,e.what());
    return 1;
}
