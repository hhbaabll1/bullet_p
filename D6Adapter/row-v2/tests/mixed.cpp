// Inspect the real non-contact pool without replacing its row solver.
// A single SI batch contains P2P, an old D6 and two opt-in D6 joints.
#include <d6r/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) do{auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::string(#x)+" code "+std::to_string(rc_)+" line "+std::to_string(__LINE__));}while(0)
using H=D6XHandle;
D6XApiV2 api{};
D6XHostV2 host{};
D6KHostV2 k{};
D6RHostV2 r{};
H session=0;
FILE* report=nullptr;
constexpr int iterations=5;
constexpr btScalar dt=btScalar(1./128);
constexpr D6XStepV2 step{D6X_ABI_V2,sizeof(D6XStepV2),1,0,dt};
int scene,flags,variant,observe,frame;
unsigned worlds=0,checked=0,skipped=0,calls[4]{};

// The independent observer samples by owner/source ordinal before and after
// each iteration. It must agree even when SI shuffles its index array.
struct Watch final : btSolverHooks {
    const btTypedConstraint* point=nullptr,*legacy=nullptr,*selected=nullptr;
    bool mixed=false;
    int prepared=0,before=0,after=0;
    btSolverRowSample initial[6];
    btScalar previous[2]{},total[2]{};
    btSolverRowKey identify(const btTypedConstraint& c,int i) override {
        unsigned id=&c==point?1:&c==legacy?2:&c==selected?3:0;
        return id?btSolverRowKey(id,unsigned(i)+1):btSolverRowKey();
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& rows) override {
        if(e.kind!=BT_HOOK_PREPARED && e.kind!=BT_HOOK_BEFORE && e.kind!=BT_HOOK_AFTER)return true;
        const int n=selected?6:4;
        if(e.backend!=BT_HOOK_SI || e.interleaved!=mixed || rows.size()!=n)return false;
        if(e.kind==BT_HOOK_PREPARED)++prepared;
        else {
            int& count=e.kind==BT_HOOK_BEFORE?before:after;
            if(e.iteration!=count++ || e.phase!=(!mixed?BT_HOOK_SINGLE:e.iteration<3?BT_HOOK_POSITION:BT_HOOK_VELOCITY))return false;
        }
        unsigned mask=0;
        for(int i=0;i<n;++i){
            btSolverRowSample row;
            if(!rows.read(i,row))return false;
            int j=(row.key.owner==1?0:row.key.owner==2?3:4)+row.source;
            if(j<0 || j>=n || (mask&(1u<<j)))return false;
            mask|=1u<<j;
            if(e.kind==BT_HOOK_PREPARED){
                initial[j]=row;
                if(j<3 && (row.lower!=-7 || row.upper!=7 || row.cfm!=.03125 || row.diagonal!=.5))return false;
            }else if(j<4){
                const auto& a=initial[j];
                if(row.lower!=a.lower || row.upper!=a.upper || row.cfm!=a.cfm ||
                   row.rhs!=a.rhs || row.diagonal!=a.diagonal)return false;
            }else if(e.kind==BT_HOOK_BEFORE){
                if(row.impulse!=total[j-4])return false;
                previous[j-4]=row.impulse;
            }else total[j-4]=row.impulse;
        }
        return mask==(1u<<n)-1;
    }
};

std::vector<double> run(){
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    const btVector3 one(1,1,1),zero(0,0,0);
    btRigidBody a(1,nullptr,&shape,one),b(2,nullptr,&shape,btVector3(2,3,4));
    btRigidBody c(1,nullptr,&shape,one),d(1,nullptr,&shape,one);
    btPoint2PointConstraint point(a,c,zero,zero);
    point.setParam(BT_CONSTRAINT_CFM,btScalar(.03125));
    point.m_setting.m_impulseClamp=7;
    btPhysXFixedConstraint fixed(a,d,btTransform::getIdentity(),btTransform::getIdentity());
    d6x::World sim(&dispatcher,&broad,&cfg);
    H w=0,ha=0,hb=0,old=0,main=0,other=0;
    OK(sim.bind(w));
    sim.setGravity(zero);
    sim.setTgsIterations(3,2);
    sim.setTgsNativeFloatArithmetic(scene==2 || scene==4);
    if(scene>=3){btPhysXCpuSceneSettings s;s.m_enabled=true;CHECK(sim.getContactRouting().setCpuSceneSettings(s).isOk());}
    auto& si=sim.getSolverInfo();
    const int mode=((flags&1)?SOLVER_RANDMIZE_ORDER:0)|((flags&2)?SOLVER_SIMD:0);
    si.m_numIterations=iterations;si.m_solverMode=mode;si.m_splitImpulse=false;
    si.m_leastSquaresResidualThreshold=-1;si.m_erp=.125;
    for(auto* rb:{&a,&b,&c,&d}){
        if(!scene && rb==&d)continue;
        rb->setFlags(0);rb->setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(rb,1,0);
    }
    b.setLinearVelocity(btVector3(.375f,.25f,-.625f));
    b.setAngularVelocity(btVector3(.5f,-.375f,.25f));
    OK(sim.track(a,ha));OK(sim.track(b,hb));
    D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
    D6XJointV2 q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.id=21;q.backend=D6X_PGS;
    q.bodies[1]=ha;
    q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
    q.desc=input.desc;q.desc.axis[1].drive={0,32,4,0,1};q.desc.axis[1].target_velocity=2;
    // The legacy joint's mass scale must not select a group kernel.
    q.desc.mass_scale.linear1=.5f;
    OK(host.create(session,w,&q,sizeof q,&old));
    auto* legacy=sim.getConstraint(0);
    q.bodies[0]=ha;q.bodies[1]=hb;q.frame_space[0]=D6X_FRAME_COM;
    q.id=22;q.desc=input.desc;
    q.desc.axis[0].motion=D6_LOCKED;
    q.desc.axis[2].drive={32,8,256,0,1};q.desc.axis[2].target_velocity=.75f;
    q.desc.frame[0].p.y=q.desc.frame[1].p.y=.125f;
    OK(k.create(session,w,&q,sizeof q,2,&main));
    auto* selected=sim.getConstraint(1);
    OK(d6::addBulletPGS(sim,point,true));
    q.id=23;q.desc=input.desc;
    if(variant==3)q.desc.omit_zero_equalities=1;
    else if(variant==2)q.desc.axis[1].motion=D6_LOCKED;
    else q.desc.angular_locked=1;
    if(variant==1 || variant==3)q.desc.mass_scale.angular1=.5f;
    if(variant==2)q.desc.mass_scale.linear0=1.5f;
    OK(k.create(session,w,&q,sizeof q,0,&other));
    if(scene)OK(d6::addPhysXTGS(sim,fixed,true));

    std::vector<double> state;
    D6RTraceV2 out{};
    CHECK(r.read(w,main,&out,sizeof out)==D6X_NO_SAMPLE);
    CHECK(r.read(w,old,&out,sizeof out)==D6_UNSUPPORTED);
    for(frame=0;frame<5;++frame){
        const bool stored=frame==1 || frame==2 || frame==4;
        const bool tgs=frame==2;
        if(frame==0 || frame==1 || frame==3 || frame==4){
            OK(r.set_stored(w,unsigned(stored)));
            CHECK(r.read(w,main,&out,sizeof out)==D6X_NO_SAMPLE);
        }
        if(frame==2 || frame==3){
            OK(host.reroute(w,main,tgs?D6X_TGS:D6X_PGS));
            CHECK(r.read(w,main,&out,sizeof out)==D6X_NO_SAMPLE);
        }
        if(frame==4 && variant){
            q.desc.mass_scale=input.desc.mass_scale;
            OK(host.update(w,other,&q,sizeof q));
        }
        b.applyCentralForce(btVector3(1,-2,.5f));b.applyTorque(btVector3(.25f,-1,2));
        Watch watch;
        watch.point=&point;watch.legacy=legacy;watch.selected=tgs?nullptr:selected;watch.mixed=scene || tgs;
        D6KTraceV2 detail{};
        if(observe==2){
            CHECK(btStepWithSolverHooks(sim,watch,dt,1,dt)==1);
            CHECK(watch.prepared==1 && watch.before==iterations && watch.after==iterations);
        }else if(observe==1)OK(k.step(w,&step,sizeof step,&main,1,&detail,sizeof detail,1));
        else OK(host.step(w,&step,sizeof step));
        CHECK(si.m_solverMode==mode && si.m_erp==.125 && si.m_numIterations==iterations);
        CHECK(r.read(w,old,&out,sizeof out)==D6_UNSUPPORTED);
        for(auto* rb:{&a,&b,&c,&d})if(rb->isInWorld()){
            const auto& pose=rb->getCenterOfMassTransform();
            if(!frame && (rb==&c || rb==&d))CHECK(rb->getLinearVelocity().length2()>0);
            for(auto v:{pose.getOrigin(),pose.getBasis()[0],pose.getBasis()[1],pose.getBasis()[2],
                        rb->getLinearVelocity(),rb->getAngularVelocity()})
                for(int i=0;i<3;++i)state.push_back(v[i]);
        }
        if(tgs){
            CHECK(r.read(w,main,&out,sizeof out)==D6X_NO_SAMPLE);
            if(observe==1)CHECK(detail.map.backend==D6X_TGS && detail.map.sampled);
            ++skipped;
        }
        const unsigned expected=variant && frame<4?D6R_SCALED:stored?D6R_STORED:D6R_NATIVE;
        for(H id:{main,other}){
            if((id==main && tgs) || (id==other && variant==3))continue;
            OK(r.read(w,id,&out,sizeof out));
            CHECK(out.count==(id==main?2u:1u) && out.stored==unsigned(stored));
            for(unsigned i=0;i<out.count;++i){
                const auto& v=out.rows[i];
                CHECK(v.kernel==expected && v.calls==iterations && std::isfinite(v.residual));
                CHECK(std::isfinite(v.total) && std::isfinite(v.previous));
                CHECK(v.position_calls==unsigned((scene || tgs)?3:(id==main?2:iterations)));
                CHECK(v.position_calls+v.velocity_calls==v.calls);
                if(id==main && observe==2)CHECK(watch.previous[i]==v.previous && watch.total[i]==v.total);
                if(id==main && observe==1){
                    CHECK(detail.map.backend==D6X_PGS && detail.map.final_total[i]==v.total);
                    CHECK(detail.rows[i].position_count==unsigned(scene?3:2));
                    CHECK(detail.rows[i].velocity_count==unsigned(scene?2:3));
                }
                for(double x:{double(v.kernel),double(v.calls),double(v.residual),double(v.previous),double(v.total)})state.push_back(x);
                ++checked;calls[expected]+=v.calls;
                std::fprintf(report,"%d,%d,%d,%d,%d,%d,%u,%u,%u,%u,%u,%u,%.17g,%.17g,%.17g\n",
                    scene,flags,variant,observe,frame,id==main?22:23,i,unsigned(v.kernel),unsigned(v.calls),
                    unsigned(v.variant),unsigned(v.position_calls),unsigned(v.velocity_calls),
                    double(v.previous),double(v.total),double(v.residual));
            }
        }
    }
    if(scene)sim.removeConstraint(&fixed);
    sim.removeConstraint(&point);
    OK(host.destroy(w,other));OK(host.destroy(w,main));OK(host.destroy(w,old));
    OK(sim.untrack(ha));OK(sim.untrack(hb));
    for(auto* rb:{&a,&b,&c,&d})if(rb->isInWorld())sim.removeRigidBody(rb);
    OK(sim.unbind());++worlds;
    return state;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);report=std::fopen(argv[2],"w");CHECK(report);
    std::fprintf(report,"scene,solver_flags,variant,observer,frame,joint,row,kernel,calls,variant_id,position_calls,velocity_calls,previous,total,residual\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    for(scene=0;scene<5;++scene)for(flags=0;flags<4;++flags)for(variant=0;variant<4;++variant){
        observe=0;const auto plain=run();
        for(observe=1;observe<=2;++observe)CHECK(plain==run());
    }
    CHECK(worlds==240 && skipped==worlds && checked==2820 && calls[1]==1800 && calls[2]==4500 && calls[3]==7800);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(report) && !std::fclose(report));
    std::printf("MIXED PASS worlds=%u rows=%u tgs=%u native=%u stored=%u scaled=%u\n",worlds,checked,skipped,calls[1],calls[2],calls[3]);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"scene=%d flags=%d variant=%d observer=%d frame=%d: %s\n",scene,flags,variant,observe,frame,e.what());
    return 1;
}
