// Couplings read the two live external axes, with no placeholder D6.
// Compare the host phase to an independently unwrapped body angle.
#include <d6l/host.hpp>
#include <d6f/host.h>
#include <BulletDynamics/ConstraintSolver/btFixedConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h>
#include "world_fixture.hpp"
#include <algorithm>
#include <vector>

namespace {
D6LHostV2 life{};
D6THostV2 phases{};
using Link=btPhysXCouplingConstraint;
using Bytes=std::vector<unsigned char>;
constexpr uint64_t leftId=(1ULL<<33)+701,rightId=(1ULL<<34)+701;
const btVector3 one(1,1,1),X(1,0,0);
constexpr int P=32,V=32;
enum Path {Dual,TripleB,TripleA};
const char* paths[]={"2","3B","3A"};
const char* stage="init";
int frame=0;
unsigned scenarios=0,switches=0,rollbacks=0,replays=0,detached=0,removed=0,wraps=0;
double maxAngle=0;
void near(double a,double b,double tolerance=5e-5){
    if(!(std::abs(a-b)<tolerance)){
        std::fprintf(stderr,"observed %.12g expected %.12g ",a,b);
        CHECK(false);
    }
}
Bytes phase(const Link& link){
    btAlignedObjectArray<unsigned char> v;
    CHECK(link.saveCouplingPhase(v).isOk() && v.size()==92);
    return Bytes(&v[0],&v[0]+v.size());
}
// Decode only the frozen, little endian BTPXCP01 phase contract.
// Compare high words too. Both parameter IDs have the same low word.
uint64_t number(const Bytes& p,int offset){
    uint64_t bits=0;
    for(int j=0;j<8;++j)bits|=uint64_t(p.at(offset+j))<<(8*j);
    return bits;
}
double coordinate(const Bytes& p,int index){
    auto bits=number(p,36+index*8);
    double value;
    std::memcpy(&value,&bits,sizeof value);
    return value;
}
double principal(const btRigidBody& body){
    const auto& m=body.getCenterOfMassTransform().getBasis();
    return std::atan2(double(m[2][1]),double(m[1][1]));
}
struct Call {
    H w;
    Path path;
    D6Status rc=D6_OK;
    D6Status advance(){
        D6TOptionsV2 options{D6T_ABI_V2,sizeof options,P,V,
            unsigned(D6T_NATIVE)|D6T_INTERLEAVED|D6T_RESTART,0};
        if(path==TripleA)return phases.step(w,&options,sizeof options,&step,sizeof step);
        return h.step(w,&step,sizeof step);
    }
    static int invoke(void* arg){
        auto& self=*static_cast<Call*>(arg);
        self.rc=self.advance();
        return self.rc==D6_OK?1:-1;
    }
};
struct Stop:btSolverHooks {
    Link* link=nullptr;
    Bytes intermediate;
    btSolverRowKey identify(const btTypedConstraint& joint,int source)override{
        if(&joint==link && source==0)return {71,1};
        return {};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b)override{
        if(e.backend==BT_HOOK_TGS && e.kind==BT_HOOK_AFTER && e.phase==BT_HOOK_VELOCITY && b.size()){
            intermediate=phase(*link);
            return false;
        }
        return true;
    }
};
void run(bool rack,Path path,int sign,const std::string& file){
    stage="setup";frame=0;
    Case f;
    auto& a=f.body;auto& sim=f.sim;
    const auto id=btTransform::getIdentity();
    btRigidBody b(1,nullptr,&f.shape,one),c(1,nullptr,&f.shape,one);
    const bool mixed=path!=Dual;
    for(auto* e:{&b,&c}){
        e->setFlags(0);e->setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(e,1,0);
    }
    sim.setTgsIterations(P,V);sim.setTgsNativeFloatArithmetic(false);
    sim.getSolverInfo().m_numIterations=P+V;
    sim.setDefaultConstraintBackend(BT_CONSTRAINT_BACKEND_BULLET);
    f.d.id=leftId;f.d.backend=path==TripleA?D6X_PGS:D6X_TGS;
    auto& d=f.d.desc;
    d.limits_are_forces=1;
    for(auto& axis:d.axis)axis.motion=D6_LOCKED;
    d.angular_locked=6;d.angular_config=D6_SWING_TWIST;
    d.twist={1024,16,4,0,1};d.angular_target={sign*.6f,0,0,.8f};
    f.create();
    H hb=0,hc=0,follower=0;OK(sim.track(b,hb));OK(sim.track(c,hc));
    auto other=f.d;
    other.id=rightId;other.bodies[1]=hb;
    other.desc.twist={};other.desc.angular_target=d6::identityPose().q;
    if(rack){other.desc.axis[0].motion=D6_FREE;other.desc.angular_locked=7;}
    btFixedConstraint rigid(a,c,id,id);
    btPhysXGearConstraint gear(a,b,id,id);
    btPhysXRackAndPinionConstraint pinion(a,b,id,id);
    Link& link=rack?static_cast<Link&>(pinion):static_cast<Link&>(gear);
    if(mixed)OK(d6::addBulletPGS(sim,rigid,true));
    OK(k.create(session,f.w,&other,sizeof other,0,&follower));
    CHECK(link.setRatio(2).isOk());
    // On a failed assertion the borrow still has to end before the stack
    // constraint and rigid bodies are destroyed.
    struct Unwind {
        d6x::World& sim;
        btTypedConstraint *coupling,*fixed;
        btRigidBody *b,*c;
        bool live=true;
        ~Unwind(){
            if(!live)return;
            for(int i=sim.getNumConstraints()-1;i>=0;--i){
                auto* q=sim.getConstraint(i);
                if(q==coupling || q==fixed)sim.removeConstraint(q);
            }
            for(auto* body:{b,c})if(body->isInWorld())sim.removeRigidBody(body);
        }
    } unwind{sim,&link,&rigid,&b,&c};
    OK(d6::addPhysXTGS(sim,link,true));
    OK(d6x::couple(f.w,link,f.j,follower));
    auto* left=link.getReference(0);auto* right=link.getReference(1);
    CHECK(left && right && left!=right);
    CHECK(&left->getRigidBodyB()==&a && &right->getRigidBodyB()==&b);
    auto sample=[&](){
        CHECK(link.getReference(0)==left && link.getReference(1)==right);
        const auto value=phase(link);
        CHECK(!std::memcmp(value.data(),"BTPXCP01",8) && value[8]==int(rack));
        CHECK(number(value,9)==leftId && number(value,22)==rightId);
        CHECK(coordinate(value,0)==2);
        return value;
    };
    stage="guards";
    const auto original=sample();
    CHECK(!original[35]);
    CHECK(d6x::couple(f.w,link,0,follower)!=D6_OK);
    CHECK(d6x::couple(f.w,link,f.j,f.j)!=D6_OK);
    CHECK(d6x::couple(f.w,link,f.j,hb)!=D6_OK);
    CHECK(d6x::couple(f.w,link,follower,f.j)!=D6_OK);
    {
        Case foreign;foreign.d.id=rightId;foreign.create();
        CHECK(d6x::couple(f.w,link,f.j,foreign.j)!=D6_OK);
        foreign.close();
    }
    CHECK(h.destroy(f.w,f.j)==D6_BUSY && h.destroy(f.w,follower)==D6_BUSY);
    D6XJointV2 move{};OK(h.get(f.w,follower,&move,sizeof move));
    move.bodies[1]=hc;
    CHECK(h.rebind(f.w,follower,&move,sizeof move)!=D6_OK);
    CHECK(sample()==original && &right->getRigidBodyB()==&b);
    OK(life.protect(f.w,1));
    Call call{f.w,path};
    auto validate=[&](){
        CHECK(sim.getTgsStatus().isOk() && link.getStatus().isOk());
        CHECK(sim.getTgsPreparedRowCount()==(call.path==TripleA?1:12));
        CHECK(sim.getBulletPreparedJointRowCount()==(call.path==TripleA?17:mixed?6:0));
        CHECK(!sim.getBulletPreparedContactRowCount());
        CHECK(sim.getInterleavedIterationCount()==(mixed?P+V:0));
        D6XJointInfoV2 first{},second{};
        OK(h.info(f.w,f.j,&first,sizeof first));OK(h.info(f.w,follower,&second,sizeof second));
        CHECK(first.id==leftId && second.id==rightId && first.feedback_valid && second.feedback_valid);
        CHECK(first.backend==unsigned(call.path==TripleA?D6X_PGS:D6X_TGS) && first.backend==second.backend);
        return first;
    };

    stage="transmission";
    OK(call.advance());
    auto motor=validate();
    CHECK(motor.completed==1 && motor.prepare_calls==1);
    // Unit masses and axial inertia. The native fixed body doubles inertia A.
    const double ja=rack?1:2,jb=rack?-2:1,ma=mixed?2:1;
    const double torque=sign*4*step.dt;
    const double impulse=-(ja*torque/ma)/(ja*ja/ma+jb*jb);
    const auto& reaction=link.getPhysXTgsFeedback();
    const double driven=reaction.m_torqueA.x()*step.dt;
    const double passive=(rack?reaction.m_forceB.x():reaction.m_torqueB.x())*step.dt;
    const double va=a.getAngularVelocity().x(),vb=rack?b.getLinearVelocity().x():b.getAngularVelocity().x();
    near(motor.torque[1][0]*step.dt,torque);
    near(driven,ja*impulse);near(passive,jb*impulse);
    near(va,(torque+driven)/ma);near(vb,passive);near(ja*va+jb*vb,0);
    CHECK(std::abs(driven)>.001 && std::abs(passive)>.001);
    if(mixed)near(c.getAngularVelocity().x(),va);
    stage="turns";
    a.setAngularVelocity(X*(16*sign));
    if(mixed)c.setAngularVelocity(a.getAngularVelocity());
    if(rack)b.setLinearVelocity(X*(8*sign));else b.setAngularVelocity(X*(-32*sign));
    double previous=0,angle=0;
    bool crossed=false;
    for(frame=1;frame<=60;++frame){
        const auto now=principal(a);
        if((previous-now)*sign>SIMD_PI)crossed=true;
        angle+=std::remainder(now-previous,2.*std::acos(-1.));previous=now;
        const double position=b.getCenterOfMassPosition().x();
        OK(call.advance());validate();
        auto image=sample();
        CHECK(image[35]==1);
        // Native phase stores angleDiff(current,previous), with the opposite
        // sign to the independent world-space displacement measured above.
        near(coordinate(image,2),-angle,.0015);
        if(rack){near(coordinate(image,5),position);near(coordinate(image,6),-angle,.0015);}
        maxAngle=std::max(maxAngle,std::abs(angle));
    }
    CHECK(crossed && sign*angle>SIMD_2_PI);++wraps;
    const auto before=sample();
    OK(d6x::couple(f.w,link,f.j,follower));CHECK(sample()==before);
    const auto pose=a.getCenterOfMassTransform();const auto speed=a.getAngularVelocity();
    stage="save";
    OK(life.save(f.w,file.c_str()));CHECK(sample()==before);
    stage="abort";
    Stop stop;stop.link=&link;
    CHECK(btRunWithSolverHooks(sim,stop,Call::invoke,&call)<0 && call.rc!=D6_OK);
    CHECK(!stop.intermediate.empty() && stop.intermediate!=before);
    CHECK(sample()==before);
    near((a.getAngularVelocity()-speed).length(),0);
    near((a.getCenterOfMassTransform().getBasis()[1]-pose.getBasis()[1]).length(),0);
    D6LStatsV2 counts{};OK(life.stats(f.w,&counts,sizeof counts));
    CHECK(counts.rolled_back==1);
    ++rollbacks;
    stage="replay";
    OK(call.advance());validate();
    auto after=sample();CHECK(after!=before);
    const auto end=a.getAngularVelocity();
    OK(life.restore(f.w,file.c_str()));
    CHECK(sample()==before);
    near((a.getAngularVelocity()-speed).length(),0);
    OK(call.advance());validate();
    CHECK(sample()==after);near((a.getAngularVelocity()-end).length(),0);
    ++replays;
    if(mixed){
        stage="reroute";
        const auto next=path==TripleA?D6X_TGS:D6X_PGS;
        OK(h.reroute(f.w,f.j,next));OK(h.reroute(f.w,follower,next));
        CHECK(sample()==after);
        call.path=path==TripleA?TripleB:TripleA;
        OK(call.advance());validate();
        near(coordinate(sample(),2)-coordinate(after,2),-sign*.125,.04);
        ++switches;
    }
    std::fprintf(out,"%s,%s,%d,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%s\n",
        rack?"RackAndPinion":"Gear",paths[path],sign,torque,driven,passive,va,vb,angle,
        coordinate(before,2),paths[call.path]);
    stage="release";
    OK(life.protect(f.w,0));
    if(mixed)sim.removeConstraint(&rigid);
    if(sign<0){
        OK(d6x::couple(f.w,link,0,0));
        CHECK(!link.getReference(0) && !link.getReference(1));
        OK(d6x::couple(f.w,link,f.j,follower));
        sim.removeConstraint(&link);
        CHECK(!link.getReference(0) && !link.getReference(1));
        OK(h.destroy(f.w,follower));
        OK(sim.untrack(hb));sim.removeRigidBody(&b);++detached;
    }else{
        sim.removeRigidBody(&b);
        CHECK(!link.getReference(0) && !link.getReference(1));
        D6XJointInfoV2 stale{};CHECK(h.info(f.w,follower,&stale,sizeof stale)==D6X_STALE);
        CHECK(sim.getNumConstraints()==1);
        ++removed;
    }
    OK(sim.untrack(hc));sim.removeRigidBody(&c);f.close();unwind.live=false;++scenarios;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"joint,mode,sign,motor,drive_reaction,follower_reaction,va,vb,angle,phase,final_mode\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    OK(d6l_query(D6L_ABI_V2,sizeof life,&life));
    for(bool rack:{false,true})for(auto path:{Dual,TripleB,TripleA})for(int sign:{-1,1})
        run(rack,path,sign,std::string(argv[2])+".phase-"+std::to_string(scenarios));
    CHECK(scenarios==12 && switches==8 && wraps==12 && rollbacks==12 && replays==12);
    CHECK(detached==6 && removed==6);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("COUPLING PASS worlds=%u switches=%u wraps=%u aborts=%u replays=%u detached=%u removed=%u peak=%.8g\n",
        scenarios,switches,wraps,rollbacks,replays,detached,removed,maxAngle);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"coupling scene=%u stage=%s frame=%d %s\n",scenarios,stage,frame,e.what());return 1;
}
