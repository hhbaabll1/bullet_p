// Read the Bullet SI pool independently of the prepared object's diagnostics.
#include <d6k/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

namespace {
#define CHECK(x) do { if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__)); } while(0)
#define OK(x) do { const auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::string(#x)+" status "+std::to_string(rc_)+" line "+std::to_string(__LINE__)); } while(0)
D6XApiV2 api{};
D6XHostV2 host{};
D6KHostV2 prep{};
D6XHandle session=0;
FILE* csv=nullptr;
constexpr unsigned iterations=5;
constexpr btScalar dt=btScalar(1./128);
unsigned rejected=0,worlds=0;
struct Coeff {
    btScalar rhs,cfm,lo,hi,diag;
    bool same(const Coeff& r) const {
        return rhs==r.rhs && cfm==r.cfm && lo==r.lo && hi==r.hi && diag==r.diag;
    }
};
struct Result {
    Coeff initial[5]{}; // 0..2 P2P, 3 unchanged V2 drive, 4 opted-in D6 lock
    btScalar rhs[iterations]{};
    unsigned phases[iterations]{},seen=0,prepared=0;
    btVector3 v[3];
};
struct Watch final : btSolverHooks {
    const btTypedConstraint *point=nullptr,*legacy=nullptr,*lock=nullptr;
    Result result{};
    bool mixed=false;
    btSolverRowKey identify(const btTypedConstraint& c,int i) override {
        unsigned owner=&c==point?1:&c==legacy?2:&c==lock?3:0;
        return owner?btSolverRowKey(owner,unsigned(i)+1):btSolverRowKey();
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& rows) override {
        if(e.kind!=BT_HOOK_PREPARED && e.kind!=BT_HOOK_BEFORE)return true;
        if(e.backend!=BT_HOOK_SI || e.interleaved!=mixed || rows.size()!=(lock?5:4))return false;
        const bool initial=e.kind==BT_HOOK_PREPARED;
        if(!initial && (e.iteration<0 || unsigned(e.iteration)!=result.seen || result.seen>=iterations))return false;
        unsigned found=0;
        for(int j=0;j<rows.size();++j){
            btSolverRowSample x;
            if(!rows.read(j,x))return false;
            const unsigned k=x.key.owner==1?unsigned(x.source):unsigned(x.key.owner)+1;
            if(k>=5 || (found&(1u<<k)))return false;
            found|=1u<<k;
            const Coeff row{x.rhs,x.cfm,x.lower,x.upper,x.diagonal};
            if(initial)result.initial[k]=row;
            else if(k<4 && !row.same(result.initial[k]))return false;
            else if(k==4)result.rhs[result.seen]=row.rhs;
        }
        if(found!=(lock?31u:15u))return false;
        if(initial)++result.prepared;
        else result.phases[result.seen++]=unsigned(e.phase);
        return true;
    }
};

Result scene(bool mixed,btScalar erp,int split,bool observe=true,bool early=false){
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    const btVector3 one(1,1,1),zero(0,0,0);
    btRigidBody a(1,nullptr,&shape,one),b(1,nullptr,&shape,one),c(1,nullptr,&shape,one);
    btPoint2PointConstraint point(a,b,zero,zero);
    point.setParam(BT_CONSTRAINT_CFM,btScalar(.03125));
    point.m_setting.m_impulseClamp=7;
    btPhysXFixedConstraint fixed(a,c,btTransform::getIdentity(),btTransform::getIdentity());
    d6x::World sim(&dispatcher,&broad,&cfg);
    D6XHandle w=0,body=0,old=0,lock=0;
    OK(sim.bind(w));
    sim.setGravity(zero);
    sim.setTgsIterations(3,2);
    auto& si=sim.getSolverInfo();
    si.m_numIterations=iterations;si.m_erp=erp;si.m_solverMode=0;si.m_splitImpulse=false;
    si.m_leastSquaresResidualThreshold=early?btScalar(1e8):btScalar(-1);
    for(auto* rb:{&a,&b,&c}){
        if(!mixed && rb==&c)continue;
        btTransform t=btTransform::getIdentity();
        t.setOrigin(rb==&b?btVector3(.375f,.125f,-.125f):btVector3(.125f,0,0));
        rb->setCenterOfMassTransform(t);rb->setInterpolationWorldTransform(t);
        rb->setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(rb,1,0);
    }
    OK(sim.track(a,body));
    D6InputV1 input{};
    OK(api.defaults(session,&input,sizeof input));
    D6XJointV2 q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.id=11;q.backend=D6X_PGS;q.bodies[1]=body;
    q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
    q.desc=input.desc;q.desc.axis[1].drive={0,32,4,0,1};q.desc.axis[1].target_velocity=2;
    OK(host.create(session,w,&q,sizeof q,&old));
    Watch watch;
    watch.mixed=mixed;watch.legacy=sim.getConstraint(0);watch.point=&point;
    q.id=12;q.desc=input.desc;q.desc.axis[0].motion=D6_LOCKED;
    const D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,dt};
    if(split==2 && observe && !early){
        CHECK(prep.create(session,w,&q,sizeof q,iterations,&lock)==D6_INVALID);
        CHECK(prep.create(session,w,&q,sizeof q,UINT32_MAX,&lock)==D6X_RANGE);
        CHECK(!lock && sim.getNumConstraints()==1);
        D6KTraceV2 result;
        std::memset(&result,0xa5,sizeof result);
        unsigned char prior[sizeof result];std::memcpy(prior,&result,sizeof result);
        CHECK(prep.step(w,&step,sizeof step,&old,1,&result,sizeof result,1)==D6_UNSUPPORTED);
        CHECK(!std::memcmp(prior,&result,sizeof result) && a.getLinearVelocity()==zero);
        rejected+=3;
    }
    if(split>=0){
        OK(prep.create(session,w,&q,sizeof q,unsigned(split),&lock));
        watch.lock=sim.getConstraint(1);
    }
    OK(d6::addBulletPGS(sim,point,true));
    if(mixed)OK(d6::addPhysXTGS(sim,fixed,true));
    if(observe)CHECK(btStepWithSolverHooks(sim,watch,dt,1,dt)==1);
    else OK(host.step(w,&step,sizeof step));
    CHECK(si.m_erp==erp && si.m_numIterations==int(iterations));
    auto& r=watch.result;
    r.v[0]=a.getLinearVelocity();r.v[1]=b.getLinearVelocity();r.v[2]=c.getLinearVelocity();
    CHECK(r.v[1].length2()>0 && (!mixed || r.v[2].length2()>0));
    if(observe){
        CHECK(r.prepared==1 && r.seen==(early?unsigned(split)+1:iterations));
        for(unsigned i=0;i<3;++i){
            const auto& x=r.initial[i];
            CHECK(x.cfm==.03125 && x.diag==.5 && x.lo==-7 && x.hi==7);
            CHECK(x.rhs==erp*(i==0?16:i==1?8:-8));
        }
        if(lock)CHECK(r.initial[4].rhs==16 && r.initial[4].diag==1);
        for(unsigned it=0;it<r.seen;++it){
            CHECK(r.phases[it]==unsigned(!mixed?BT_HOOK_SINGLE:it<3?BT_HOOK_POSITION:BT_HOOK_VELOCITY));
            if(lock)CHECK(r.rhs[it]==((mixed?it<3:!split || it<unsigned(split))?16:0));
            for(unsigned i=0;i<(lock?5u:4u);++i){
                const auto& x=r.initial[i];
                std::fprintf(csv,"%u,%.6g,%d,%u,%u,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                    unsigned(mixed),double(erp),split,unsigned(early),it,r.phases[it],i,
                    double(x.rhs),double(i==4?r.rhs[it]:x.rhs),double(x.cfm),double(x.lo),double(x.hi),double(x.diag));
            }
        }
    }
    if(mixed)sim.removeConstraint(&fixed);
    sim.removeConstraint(&point);
    if(lock)OK(host.destroy(w,lock));
    OK(host.destroy(w,old));OK(sim.untrack(body));
    for(auto* rb:{&a,&b,&c})if(rb->isInWorld())sim.removeRigidBody(rb);
    OK(sim.unbind());
    ++worlds;
    return r;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);
    csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"mixed,erp,split,early,iteration,phase,row,prepared_rhs,actual_rhs,cfm,lower,upper,diagonal\n");
    D6XHandle module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],uint32_t(std::strlen(argv[1])),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof prep,&prep));
    for(bool mixed:{false,true}){
        Result previous{};
        for(btScalar erp:{btScalar(.125),btScalar(.5)}){
            auto baseline=scene(mixed,erp,-1);
            for(int split:{0,2}){
                auto hooked=scene(mixed,erp,split);
                auto plain=scene(mixed,erp,split,false);
                for(unsigned i=0;i<4;++i)CHECK(baseline.initial[i].same(hooked.initial[i]));
                for(unsigned i=0;i<3;++i)CHECK(plain.v[i]==hooked.v[i]);
                if(erp==.5){
                    CHECK(previous.initial[0].rhs!=hooked.initial[0].rhs);
                    CHECK(previous.initial[3].same(hooked.initial[3]));
                    CHECK(previous.initial[4].same(hooked.initial[4]));
                }else previous=hooked;
            }
        }
    }
    scene(false,.125,2,true,true);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(csv) && !std::fclose(csv));
    std::printf("GUARDS PASS worlds=%u invalid=%u scalar=%zu\n",worlds,rejected,sizeof(btScalar));
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"guards: %s\n",e.what());return 1;}
