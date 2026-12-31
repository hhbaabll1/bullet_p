// Fail after a real velocity sweep, then after integration. Compare against a
// separate world that only executes the successfully committed substeps.
#include <d6l/host.h>
#include <d6f/host.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include "world_fixture.hpp"

namespace {
D6THostV2 phases{};
D6CHostV2 cache{};
D6LHostV2 life{};
const btVector3 one(1,1,1),X(1,0,0);
const char* stage="startup";
unsigned mode=0,native=0,records=0,aborts=0,retries=0;
const char* names[]={"1","3A","2","3B"};
const unsigned routes[]={D6X_ROUTE_1,D6X_ROUTE_3A,D6X_ROUTE_2,D6X_ROUTE_3B};
bool paired(){return mode<2;}
bool withPoint(){return mode!=2;}
bool withFixed(){return mode!=0;}
unsigned postCalls=0;
void refusePost(btDynamicsWorld*,btScalar){
    ++postCalls;
    throw std::runtime_error("intentional post-integration failure");
}
void same(const btVector3& a,const btVector3& b){
    CHECK(a.x()==b.x() && a.y()==b.y() && a.z()==b.z());
}
struct Image {
    btTransform pose,interp;
    btQuaternion rotation;
    btVector3 linear,angular,iv,iw,force,torque,push,turn;
    int active,flags;
    btScalar timer,hit;
    explicit Image(const btRigidBody& b):
        pose(b.getCenterOfMassTransform()),interp(b.getInterpolationWorldTransform()),
        rotation(b.getCenterOfMassRotation()),linear(b.getLinearVelocity()),angular(b.getAngularVelocity()),
        iv(b.getInterpolationLinearVelocity()),iw(b.getInterpolationAngularVelocity()),
        force(b.getTotalForce()),torque(b.getTotalTorque()),push(b.getPushVelocity()),turn(b.getTurnVelocity()),
        active(b.getActivationState()),flags(b.getFlags()),timer(b.getDeactivationTime()),hit(b.getHitFraction()){}
    void match(const btRigidBody& b)const{
        CHECK(pose==b.getCenterOfMassTransform() && rotation==b.getCenterOfMassRotation());
        CHECK(interp==b.getInterpolationWorldTransform());
        same(linear,b.getLinearVelocity());same(angular,b.getAngularVelocity());
        same(iv,b.getInterpolationLinearVelocity());same(iw,b.getInterpolationAngularVelocity());
        same(force,b.getTotalForce());same(torque,b.getTotalTorque());
        same(push,b.getPushVelocity());same(turn,b.getTurnVelocity());
        CHECK(active==b.getActivationState() && flags==b.getFlags());
        CHECK(timer==b.getDeactivationTime() && hit==b.getHitFraction());
    }
};
struct Stop final:btSolverHooks {
    const btTypedConstraint* drive=nullptr;
    unsigned stopAt=0,stopped=0,visited=0;
    double first[3]{},last=0;
    btSolverRowKey identify(const btTypedConstraint& c,int source)override{
        if(&c==drive && source==0)return {1,1};
        return {};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& batch)override{
        if(!e.substep || e.substep>3 || batch.size()!=1 ||
           e.backend!=(paired()?BT_HOOK_SI:BT_HOOK_TGS))return false;
        btSolverRowSample x;
        if(!batch.read(0,x) || x.key.owner!=1)return false;
        if(e.kind==BT_HOOK_BEFORE && e.phase==BT_HOOK_POSITION && e.iteration==0){
            first[e.substep-1]=x.impulse;++visited;
        }
        if(e.kind==BT_HOOK_AFTER && e.phase==BT_HOOK_VELOCITY && stopAt==e.substep){
            last=x.impulse;++stopped;return false;
        }
        return true;
    }
};
struct Rig:Case {
    btRigidBody b{1,nullptr,&shape,one},c{1,nullptr,&shape,one};
    btPoint2PointConstraint point{body,b,zero,zero};
    btPhysXFixedConstraint fixed{body,c,btTransform::getIdentity(),btTransform::getIdentity()};
    btJointFeedback reaction{};
    H hb=0,hc=0;
    bool reference;
    D6Status result=D6_OK;
    D6XStepV2 request=step;
    explicit Rig(bool ref):reference(ref) {
        sim.getSolverInfo().m_numIterations=6;
        sim.setTgsIterations(4,2);sim.setTgsNativeFloatArithmetic(native!=0);
        d.backend=paired()?D6X_PGS:D6X_TGS;
        d.desc.limits_are_forces=1;d.desc.axis[0].motion=D6_FREE;
        d.desc.axis[0].drive={0,128,8,0,1};d.desc.axis[0].target_velocity=16;
        create();
        auto add=[&](btRigidBody& ball,H& id){
            ball.setFlags(0);ball.setActivationState(DISABLE_DEACTIVATION);
            sim.addRigidBody(&ball,1,0);OK(sim.track(ball,id));
        };
        if(withPoint()){
            add(b,hb);point.setJointFeedback(&reaction);
            OK(d6::addBulletPGS(sim,point,true));
        }
        if(withFixed()){
            add(c,hc);OK(d6::addPhysXTGS(sim,fixed,true));
        }
        OK(life.capacity(w,j,8));
        D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,D6C_SNAPSHOT|D6C_CACHE|D6C_APPLY,0};
        OK(cache.configure(w,j,&opt,sizeof opt));
        if(!reference)OK(life.protect(w,1));
    }
    void finish(){
        if(!reference)OK(life.protect(w,0));
        if(withFixed()){sim.removeConstraint(&fixed);OK(sim.untrack(hc));sim.removeRigidBody(&c);}
        if(withPoint()){sim.removeConstraint(&point);OK(sim.untrack(hb));sim.removeRigidBody(&b);}
        close();
    }
    static int invoke(void* x){
        auto& f=*static_cast<Rig*>(x);
        D6TOptionsV2 o{D6T_ABI_V2,sizeof o,4,2,
            unsigned(D6T_NATIVE)|D6T_RESTART|D6T_WARM,0};
        if(mode==1)o.flags|=D6T_INTERLEAVED;
        f.result=paired()?phases.step(f.w,&o,sizeof o,&f.request,sizeof f.request)
                         :h.step(f.w,&f.request,sizeof f.request);
        return f.result==D6_OK?int(f.request.substeps):-1;
    }
    void run(unsigned count,unsigned stop=0,bool post=false){
        Stop hook;hook.drive=sim.getConstraint(0);hook.stopAt=stop;
        postCalls=0;
        if(post)sim.setInternalTickCallback(refusePost);
        request.substeps=count;
        const int code=btRunWithSolverHooks(sim,hook,invoke,this);
        if(post)sim.setInternalTickCallback(nullptr);
        CHECK(postCalls==unsigned(post) && hook.stopped==unsigned(stop!=0));
        CHECK(hook.visited==(stop?stop:count));
        if(stop || post){
            CHECK(code<0 && result!=D6_OK);++aborts;
            if(stop){
                CHECK(hook.first[0]==0 && std::abs(hook.first[1])>0);
                CHECK(std::abs(std::abs(hook.last)-8*step.dt)<2e-6);
            }
        }else{
            OK(result);CHECK(code==int(count));
            CHECK(hook.first[0]==0);
        }
    }
    void load(){
        // Distinct sentinels cannot be reconstructed by copying the COM state.
        auto p=btTransform::getIdentity();p.getOrigin()=btVector3(.5f,.25f,.125f);
        body.setInterpolationWorldTransform(p);
        body.setInterpolationLinearVelocity(btVector3(3,4,5));
        body.setInterpolationAngularVelocity(btVector3(6,7,8));
        body.setPushVelocity(btVector3(1,2,3));body.setTurnVelocity(btVector3(4,5,6));
        body.setHitFraction(.375f);body.forceActivationState(ACTIVE_TAG);body.setDeactivationTime(.125f);
        body.applyCentralForce(8*X);body.applyTorque(2*X);
        if(withPoint()){
            point.internalSetAppliedImpulse(.375f);
            reaction.m_appliedForceBodyA=btVector3(7,8,9);
        }
    }
    double momentum()const{
        return double(body.getLinearVelocity().x())+(withPoint()?double(b.getLinearVelocity().x()):0)
            +(withFixed()?double(c.getLinearVelocity().x()):0);
    }
    void match(const Rig& ref)const{
        Image(ref.body).match(body);
        if(withPoint())Image(ref.b).match(b);
        if(withFixed())Image(ref.c).match(c);
        D6LSampleV2 a[8]{},b0[8]{};uint32_t n=0,m=0;
        OK(life.history(w,j,a,sizeof a[0],8,&n));
        OK(life.history(ref.w,ref.j,b0,sizeof b0[0],8,&m));
        CHECK(n==m && n>0);
        for(uint32_t i=0;i<n;++i){
            CHECK(a[i].sequence==i+1 && a[i].sequence==b0[i].sequence);
            CHECK(a[i].revision==b0[i].revision && a[i].backend==b0[i].backend);
            CHECK(a[i].dt==step.dt && a[i].dt==b0[i].dt && !a[i].broken && !b0[i].broken);
            for(int axis=0;axis<3;++axis){
                CHECK(a[i].host_linear_impulse[axis]==b0[i].host_linear_impulse[axis]);
                CHECK(a[i].host_angular_impulse[axis]==b0[i].host_angular_impulse[axis]);
                for(int side=0;side<2;++side){
                    CHECK(a[i].force[side][axis]==b0[i].force[side][axis]);
                    CHECK(a[i].torque[side][axis]==b0[i].torque[side][axis]);
                    CHECK(a[i].linear_impulse[side][axis]==b0[i].linear_impulse[side][axis]);
                    CHECK(a[i].angular_impulse[side][axis]==b0[i].angular_impulse[side][axis]);
                }
            }
        }
    }
    void verify(unsigned done,unsigned rejected,bool success){
        D6LStatsV2 v{};OK(life.stats(w,&v,sizeof v));
        CHECK(v.committed==done && v.rolled_back==rejected && !v.failed);
        uint32_t count=0;
        OK(life.history(w,j,nullptr,sizeof(D6LSampleV2),0,&count));
        D6XJointInfoV2 state{};OK(h.info(w,j,&state,sizeof state));
        CHECK(state.completed==done && count==done && state.enabled && !state.broken);
        CHECK(bool(state.feedback_valid)==success && bool(state.batch_valid)==success);
        D6CReportV2 report{};
        if(success){
            OK(cache.report(w,j,&report,sizeof report));
            CHECK(report.route==routes[mode] && report.active_count==1 && !report.nonzero_seed_rows);
            CHECK(!report.position_seed_rows && !report.velocity_seed_rows);
        }else{
            CHECK(cache.report(w,j,&report,sizeof report)==D6X_NO_SAMPLE);
            if(paired()){
                D6TTraceV2 trace{};
                CHECK(phases.read(w,j,&trace,sizeof trace)==D6X_NO_SAMPLE);
            }
        }
        std::fprintf(out,"%s,%u,%s,%d,%u,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g\n",
            names[mode],native,stage,int(result),done,rejected,count,
            double(body.getCenterOfMassPosition().x()),double(body.getLinearVelocity().x()),
            momentum(),double(body.getTotalForce().x()),double(body.getTotalTorque().x()));
        ++records;
    }
};
void trial(){
    stage="setup";Rig actual(false),ref(true);
    stage="cancel_second";ref.run(1);actual.run(3,2);
    actual.verify(1,1,false);actual.match(ref);
    CHECK(actual.body.getCenterOfMassPosition().x()>0 && actual.momentum()>.05);
    stage="cancel_post";actual.load();ref.load();
    actual.run(1,0,true);actual.verify(1,2,false);actual.match(ref);
    if(withPoint()){
        CHECK(actual.point.internalGetAppliedImpulse()==.375f && actual.point.isEnabled());
        same(actual.reaction.m_appliedForceBodyA,btVector3(7,8,9));
    }
    stage="cold_retry";const double before=actual.momentum();
    OK(cache.clear(ref.w,ref.j));ref.run(1);actual.run(1);
    actual.verify(2,2,true);actual.match(ref);
    // Total motor + external linear impulse, independent of internal transfer.
    CHECK(std::abs(actual.momentum()-before-16*step.dt)<3e-6);
    CHECK(actual.body.getAngularVelocity().x()>0);
    same(actual.body.getTotalForce(),zero);same(actual.body.getTotalTorque(),zero);
    ++retries;
    actual.finish();ref.finish();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"route,native,stage,status,committed,rolled_back,history,x,vx,px,force_x,torque_x\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(d6l_query(D6L_ABI_V2,sizeof life,&life));
    for(mode=0;mode<4;++mode)for(native=0;native<2;++native)trial();
    CHECK(records==24 && aborts==16 && retries==8);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("ROLLBACK PASS records=%u aborts=%u retries=%u\n",records,aborts,retries);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"rollback mode=%u native=%u stage=%s records=%u %s\n",mode,native,stage,records,e.what());
    return 1;
}
