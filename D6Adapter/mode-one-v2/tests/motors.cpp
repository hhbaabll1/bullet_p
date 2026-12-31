// Exact two-unit-mass fixtures. A D6 lock on Z puts a passive or powered
// Bullet row in the paired island without altering its X / angular response.
#include <d6m/host.h>
#include <d6x/host.hpp>
#include <pgs_joints.hpp>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
namespace {
using namespace pgs;
using H=D6XHandle;
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) CHECK((x)==D6_OK)
D6XApiV2 api{};
D6XHostV2 host{};
D6KHostV2 k{};
D6THostV2 t{};
H session=0;
constexpr double dt=1./64;
FILE* out=nullptr;
Case kind=Point;
int sign=1,restart=0,cut=0;
unsigned worlds=0,breaks=0;
bool near(double a,double b){return std::abs(a-b)<1e-6;}
struct Watch final:btSolverHooks{
    btTypedConstraint* native=nullptr;
    btSolverRowSample first[3],last[3];
    int index=-1,n[3]{};
    btSolverRowKey identify(const btTypedConstraint& x,int i)override{
        return {&x==native?1u:2u,unsigned(i)+1};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b)override{
        if(e.kind!=BT_HOOK_BEFORE && e.kind!=BT_HOOK_AFTER)return true;
        if(e.backend!=BT_HOOK_SI || e.phase<1 || e.phase>2)return false;
        bool found=false;
        for(int i=0;i<b.size();++i){
            btSolverRowSample s;
            if(!b.read(i,s))return false;
            if(s.key.owner!=1)continue;
            if(index<0 && s.rhs!=0)index=s.source;
            if(index<0 || s.source!=index)continue;
            found=true;
            if(e.kind==BT_HOOK_BEFORE){
                if(!n[e.phase]++)first[e.phase]=s;
            }else last[e.phase]=s;
        }
        return found;
    }
    static int advance(void* ptr){
        D6TOptionsV2 o{D6T_ABI_V2,sizeof o,6,6,unsigned(D6T_NATIVE)|(restart?unsigned(D6T_RESTART):0u),0};
        D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,dt};
        return t.step(*static_cast<H*>(ptr),&o,sizeof o,&tick,sizeof tick)==D6_OK?1:-1;
    }
};
void run(){
    const bool motor=kind!=Point && kind!=Fixed,angular=kind==Hinge;
    const btVector3 zero(0,0,0),one(1,1,1);
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    btRigidBody a(1,nullptr,&shape,one),b(1,nullptr,&shape,one);
    btJointFeedback fb{};
    std::unique_ptr<btTypedConstraint> p(makeJoint(kind,a,b));
    p->enableFeedback(true);p->setJointFeedback(&fb);
    if(angular)static_cast<btHingeConstraint&>(*p).enableAngularMotor(true,2*sign,.25);
    if(kind==Slider){
        auto& s=static_cast<btSliderConstraint&>(*p);
        s.setPoweredLinMotor(true);s.setTargetLinMotorVelocity(2*sign);s.setMaxLinMotorForce(16);
    }
    if(kind==Generic){
        auto* m=static_cast<btGeneric6DofConstraint&>(*p).getTranslationalLimitMotor();
        m->m_enableMotor[1]=false;m->m_enableMotor[0]=true;
        m->m_targetVelocity[0]=2*sign;m->m_maxMotorForce[0]=16;
    }
    if(motor)p->setParam(BT_CONSTRAINT_CFM,.03125,angular?5:0);
    else{
        auto x=btTransform::getIdentity();x.setOrigin(btVector3(sign/16.,0,0));
        b.setCenterOfMassTransform(x);b.setInterpolationWorldTransform(x);
    }
    if(cut)p->setBreakingImpulseThreshold(.125);
    d6x::World sim(&dispatcher,&broad,&config);
    H w=0,id=0,j=0;
    OK(sim.bind(w));sim.setGravity(zero);
    auto& si=sim.getSolverInfo();
    si.m_solverMode=0;si.m_splitImpulse=false;si.m_erp=.25;
    for(auto* rb:{&a,&b}){
        rb->setFlags(0);rb->setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(rb,1,0);
    }
    OK(sim.track(a,id));
    D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
    D6XJointV2 q{};q.version=D6X_ABI_V2;q.size=sizeof q;q.id=78;q.backend=D6X_PGS;
    q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;q.bodies[1]=id;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
    q.desc=input.desc;q.desc.axis[2].motion=D6_LOCKED;
    OK(k.create(session,w,&q,sizeof q,0,&j));
    OK(d6::addBulletPGS(sim,*p,true));
    Watch watch;watch.native=p.get();
    CHECK(btRunWithSolverHooks(sim,watch,Watch::advance,&w)==1);
    auto& x=watch.first[1];auto& y=watch.first[2];
    auto& u=watch.last[1];auto& v=watch.last[2];
    CHECK(watch.n[1]==6 && watch.n[2]==6 && si.m_erp==.25);
    CHECK(x.impulse==0 && y.impulse==(restart?0:u.impulse));
    CHECK(x.cfm==y.cfm && x.lower==y.lower && x.upper==y.upper && x.diagonal==.5 && y.diagonal==.5);
    const double cap=cut?.125:.25;
    if(motor){
        CHECK(x.cfm==.03125 && x.lower==-cap && x.upper==cap);
        CHECK(x.rhs==(kind==Slider?-sign:sign) && y.rhs==x.rhs);
        CHECK(u.impulse==cap*x.rhs && v.impulse==u.impulse);
    }else{
        CHECK(near(std::abs(x.rhs),.5) && y.rhs==0 && near(v.impulse,0));
        CHECK(near(a.getCenterOfMassPosition().x(),sign*dt*.5));
        CHECK(near(b.getCenterOfMassPosition().x(),sign*(1./16-dt*.5)));
    }
    const auto axis=angular?2:0;
    const auto va=(angular?a.getAngularVelocity():a.getLinearVelocity())[axis];
    const auto vb=(angular?b.getAngularVelocity():b.getLinearVelocity())[axis];
    const auto fa=(angular?fb.m_appliedTorqueBodyA:fb.m_appliedForceBodyA)[axis];
    const auto fbv=(angular?fb.m_appliedTorqueBodyB:fb.m_appliedForceBodyB)[axis];
    CHECK(near(va,-vb) && near(fa*dt,va) && near(fbv*dt,vb));
    CHECK(near(va,(angular?v.angular[0]:v.linear[0])[axis]*v.impulse));
    CHECK(near(std::abs(va),motor?cap:0) && p->isEnabled()==!cut);
    std::fprintf(out,"%s,%d,%d,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",names[kind],
        sign,restart,cut,watch.index,double(x.rhs),double(y.rhs),double(x.cfm),double(x.lower),double(x.upper),
        double(u.impulse),double(v.impulse),double(va),double(fa));
    ++worlds;breaks+=cut;
    sim.removeConstraint(p.get());OK(host.destroy(w,j));OK(sim.untrack(id));
    sim.removeRigidBody(&a);sim.removeRigidBody(&b);OK(sim.unbind());
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"kind,sign,restart,broken,index,p_rhs,v_rhs,cfm,lower,upper,p_total,v_total,velocity_a,feedback_a\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof t,&t));
    for(auto type:{Point,Fixed,Hinge,Slider,Generic})for(sign=-1;sign<=1;sign+=2)for(restart=0;restart<2;++restart){
        kind=type;cut=0;run();if(kind==Hinge){cut=1;run();}
    }
    CHECK(worlds==24 && breaks==4);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("MOTORS PASS worlds=%u breaks=%u\n",worlds,breaks);return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"%s sign=%d restart=%d cut=%d: %s\n",names[kind],sign,restart,cut,e.what());return 1;
}
