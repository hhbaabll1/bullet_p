// The bridge's immutable C descriptor mapping lives in one translation unit.
#include "prep.cpp"
#include "orientation.h"
#include "motion.h"
#include "PhysXRowResponse.h"
#include "PhysXZeroRows.h"
#include "PxImmediateMode.h"
#include "DySolverConstraint1D.h"
#include "CmUtils.h"
#include "foundation/PxFPU.h"
#include <vector>
#include <array>
#include <cstdlib>
#include <cfloat>
#include <new>

namespace {
using namespace physx;
using namespace physx::aos;
using Header=Dy::SolverConstraint1DHeader;
using Row=Dy::SolverConstraint1D;
struct Arena final:PxConstraintAllocator{
    std::vector<void*> blocks;
    ~Arena(){for(auto p:blocks)std::free(p);}
    PxU8* reserveConstraintData(PxU32 size)override{
        void* p=nullptr;
        if(posix_memalign(&p,16,size))throw std::bad_alloc();
        try{blocks.push_back(p);}catch(...){std::free(p);throw;}
        return static_cast<PxU8*>(p);
    }
    PxU8* reserveFrictionData(PxU32 size)override{return reserveConstraintData(size);}
};
struct Block{
    uint32_t a=0,b=0;
    Header* h=nullptr;
    Row* r=nullptr;
};
D6Status defaultDesc(D6DescV1* d,uint32_t n){
    if(!d)return D6_INVALID;
    if(n!=sizeof *d)return D6_BUFFER_SIZE;
    D6InputV1 x{};
    auto rc=defaults(&x,sizeof x);
    if(!rc)*d=x.desc;
    return rc;
}
bool zero(D6Vec3 x){return x.x==0 && x.y==0 && x.z==0;}
D6Status body(const D6YBody& b,float dt,PxSolverBodyData& out,PxMat33& inertia){
    if(!valid(b.pose)||!PxIsFinite(b.inverse_mass)||b.inverse_mass<0)return D6_INVALID;
    if(!b.inverse_mass){
        if(!zero(b.linear)||!zero(b.angular)||!zero(b.force)||!zero(b.torque)||!zero(b.inverse_inertia))return D6_INVALID;
        immediate::PxConstructStaticSolverBody(transform(b.pose),out);
        inertia=PxMat33(PxZero);
        return D6_OK;
    }
    alignas(16) immediate::PxRigidBodyData d{};
    d.invMass=b.inverse_mass;d.invInertia=vec(b.inverse_inertia);
    if(!d.invInertia.isFinite()||d.invInertia.minElement()<0)return D6_INVALID;
    d.body2World=transform(b.pose);
    Cm::transformInertiaTensor(d.invInertia,PxMat33Padded(d.body2World.q),inertia);
    d.linearVelocity=vec(b.linear)+(vec(b.force)*d.invMass)*dt;
    d.angularVelocity=vec(b.angular)+(inertia*vec(b.torque))*dt;
    if(!d.linearVelocity.isFinite()||!d.angularVelocity.isFinite())return D6_INVALID;
    d.maxLinearVelocitySq=d.maxAngularVelocitySq=d.maxContactImpulse=d.maxDepenetrationVelocity=PX_MAX_F32;
    immediate::PxConstructSolverBodies(&d,&out,1,PxVec3(0),dt,false);
    return D6_OK;
}
D6Status build(const D6YJoint& j,const D6YStep& s,Arena& arena,PxSolverBody* v,PxSolverBodyData* data,
               const PxMat33* tensors,Block& block,D6YTrace& trace){
    const auto a=j.a,b=j.b;
    if(a>=s.body_count||b>=s.body_count||a==b||(!data[a].invMass&&!data[b].invMass))return D6_INVALID;
    auto desc=j.raw;
    if(desc.allow_pair_reduction||desc.allow_small_scaled_response)return D6_UNSUPPORTED;
    px::D6Drive p;
    if(!d6b::setter(desc)||!convert(desc,p))return D6_INVALID;
    px::D6DriveRows source{};
    const auto& ta=data[a].body2World;const auto& tb=data[b].body2World;
    if(!px::prepareD6Drive(p,ta,tb,source))return D6_SOURCE_REJECTED;
    if(unsigned(source.count)>D6PREP_MAX_ROWS)return D6_CAPACITY;
    trace.source_count=source.count;
    if(!source.count)return D6_OK;
    const auto m=p.massScale;
    // Original response admission has to run before any reciprocal is computed.
    // This scratch copy is never passed through the SDK preprocessor a second time.
    px::PreprocessMass mass;mass.scales=m;mass.invMass0=data[a].invMass;mass.invMass1=data[b].invMass;
    mass.sqrtInvInertia0=data[a].sqrtInvInertia;mass.sqrtInvInertia1=data[b].sqrtInvInertia;
    px::D6DriveRows check{};px::D6RowTransform map{};
    if(!px::preprocessD6Rows(source,mass,p.preprocessing,check,map))return D6_SOURCE_REJECTED;
    px::D6RowSelection selection{};
    if(p.omitSatisfiedZeroEqualities&&!px::compactD6ZeroEqualities(source,check,map,check,map,selection))return D6_SOURCE_REJECTED;
    if(!check.count)return D6_OK;
    for(int k=0;k<check.count;++k){
        auto& r=check.rows[k];
        const float response=r.linear0.magnitudeSquared()*mass.invMass0*m.linear0+
            r.linear1.magnitudeSquared()*mass.invMass1*m.linear1+
            r.angular0.dot(tensors[a]*r.angular0)*m.angular0+r.angular1.dot(tensors[b]*r.angular1)*m.angular1;
        using Status=px::RowResponseStatus;
        auto status=px::inspectRowResponse(r,response,FLT_EPSILON);
        if(status==Status::TinyPositive)return D6Y_TINY;
        if(status==Status::ZeroJacobianInconsistentHardEquality)return D6Y_CONTRADICTORY;
        if(status!=Status::Regular)return D6_SOURCE_REJECTED;
    }
    if(check.count!=source.count)return D6_UNSUPPORTED;
    PxSolverConstraintDesc d{};
    d.bodyA=v+a;d.bodyB=v+b;d.bodyADataIndex=a;d.bodyBDataIndex=b;
    d.linkIndexA=d.linkIndexB=PxSolverConstraintDesc::RIGID_BODY;
    PxSolverConstraintPrepDesc k{};
    k.desc=&d;k.body0=d.bodyA;k.body1=d.bodyB;k.data0=data+a;k.data1=data+b;
    k.bodyFrame0=ta;k.bodyFrame1=tb;
    k.bodyState0=data[a].invMass?PxSolverConstraintPrepDesc::eDYNAMIC_BODY:PxSolverConstraintPrepDesc::eSTATIC_BODY;
    k.bodyState1=data[b].invMass?PxSolverConstraintPrepDesc::eDYNAMIC_BODY:PxSolverConstraintPrepDesc::eSTATIC_BODY;
    k.invMassScales=PxConstraintInvMassScale(m.linear0,m.angular0,m.linear1,m.angular1);
    k.disablePreprocessing=p.preprocessing==px::PreprocessMode::Legacy||p.preprocessing==px::PreprocessMode::SortOnly;
    k.improvedSlerp=p.preprocessing==px::PreprocessMode::ImprovedSlerp;
    k.driveLimitsAreForces=p.limitsAreForces;k.linBreakForce=k.angBreakForce=PX_MAX_F32;
    PxTransform32 cb;transformMultiply<true,true>(cb,PxTransform32(tb),PxTransform32(p.frame1));
    k.body0WorldOffset=cb.p-ta.p;k.rows=source.rows;k.numRows=source.count;
    PxConstraintBatchHeader batch{0,1,0};
    if(!immediate::PxCreateJointConstraints(&batch,1,&k,arena,nullptr,s.dt,1.f/s.dt)||!d.constraint)return D6_SOURCE_REJECTED;
    auto* h=reinterpret_cast<Header*>(d.constraint);
    if(h->count!=source.count)return D6_SOURCE_REJECTED;
    auto* packed=reinterpret_cast<Row*>(d.constraint+sizeof(Header));
    block={a,b,h,packed};
    trace.mass0=h->invMass0D0;trace.mass1=h->invMass1D1;
    trace.inertia0=h->angularInvMassScale0;trace.inertia1=-h->angularInvMassScale1;
    trace.count=h->count;
    for(int i=0;i<h->count;++i){
        auto& r=packed[i];
        if(!std::isfinite(r.constant)||!std::isfinite(r.unbiasedConstant)||!std::isfinite(r.velMultiplier)||
           !std::isfinite(r.impulseMultiplier)||!r.lin0.isFinite()||!r.lin1.isFinite()||
           !r.ang0.isFinite()||!r.ang1.isFinite())return D6Y_NONFINITE;
        trace.rows[i]={pack(r.lin0),pack(r.lin1),pack(r.ang0),pack(r.ang1),r.constant,
                       r.unbiasedConstant,r.velMultiplier,r.impulseMultiplier,r.minImpulse,r.maxImpulse,0,0};
    }
    return D6_OK;
}
// Independent serial PGS over rigid packed rows. Angular state is in
// square-root inertia coordinates. Accumulate from the clamped delta.
static void sweep(Block& b,PxSolverBody* v){
    if(!b.h)return;
    auto& x=v[b.a];auto& y=v[b.b];
    Vec3V lx=V3LoadA(x.linearVelocity),ly=V3LoadA(y.linearVelocity);
    Vec3V ax=V3LoadA(x.angularState),ay=V3LoadA(y.angularState);
    for(uint32_t i=0;i<b.h->count;++i){
        auto& r=b.r[i];
        const auto jx=V3LoadA(r.lin0),jy=V3LoadA(r.lin1),kx=V3LoadA(r.ang0),ky=V3LoadA(r.ang1);
        const auto u=V3MulAdd(lx,jx,V3Mul(ax,kx)),w=V3MulAdd(ly,jy,V3Mul(ay,ky));
        const auto speed=V3SumElems(V3Sub(u,w));
        const auto old=FLoad(r.appliedForce);
        const auto rhs=FScaleAdd(FLoad(r.velMultiplier),speed,FLoad(r.constant));
        const auto trial=FScaleAdd(FLoad(r.impulseMultiplier),old,rhs);
        const auto value=FMin(FLoad(r.maxImpulse),FMax(FLoad(r.minImpulse),trial));
        const auto d=FSub(value,old);
        FStore(value,&r.appliedForce);
        lx=V3ScaleAdd(jx,FMul(d,FLoad(b.h->invMass0D0)),lx);
        ly=V3NegScaleSub(jy,FMul(d,FLoad(b.h->invMass1D1)),ly);
        ax=V3ScaleAdd(kx,FMul(d,FLoad(b.h->angularInvMassScale0)),ax);
        ay=V3ScaleAdd(ky,FMul(d,FLoad(b.h->angularInvMassScale1)),ay);
    }
    V3StoreA(lx,x.linearVelocity);V3StoreA(ly,y.linearVelocity);
    V3StoreA(ax,x.angularState);V3StoreA(ay,y.angularState);
}
D6Status execute(const D6YStep& s,D6YState* dst,D6YTrace* dstTrace){
    const unsigned n=s.body_count,m=s.joint_count;
    PxSIMDGuard guard;
    std::vector<PxSolverBody> vel(n);
    std::vector<PxSolverBodyData> data(n);
    std::vector<PxMat33> tensors(n);
    std::vector<D6YState> state(n);
    std::vector<D6YTrace> trace(m);
    std::vector<Block> blocks(m);
    std::vector<PxVec3> linear(n),angular(n);
    Arena arena;
    for(unsigned i=0;i<n;++i){
        auto rc=body(s.bodies[i],s.dt,data[i],tensors[i]);if(rc)return rc;
        vel[i].linearVelocity=vel[i].angularState=PxVec3(0.f);
    }
    for(unsigned j=0;j<m;++j){
        auto rc=build(s.joints[j],s,arena,vel.data(),data.data(),tensors.data(),blocks[j],trace[j]);
        if(rc)return rc;
    }
    std::vector<Block> traversal=blocks;
    if(s.dynamic_first)std::stable_partition(traversal.begin(),traversal.end(),[&](const Block& b){
        return data[b.a].invMass && data[b.b].invMass;
    });
    for(unsigned it=0;it<s.positions;++it)for(auto& b:traversal)sweep(b,vel.data());
    for(unsigned i=0;i<n;++i){
        linear[i]=vel[i].linearVelocity;angular[i]=vel[i].angularState;
        if(s.restart)vel[i].linearVelocity=vel[i].angularState=PxVec3(0);
    }
    for(unsigned j=0;j<m;++j)for(unsigned i=0;i<trace[j].count;++i){
        auto& r=blocks[j].r[i];
        trace[j].rows[i].position_impulse=r.appliedForce;
        r.constant=r.unbiasedConstant;
        if(s.restart)r.appliedForce=0;
    }
    for(unsigned it=0;it<s.velocities;++it)for(auto& b:traversal)sweep(b,vel.data());
    for(unsigned j=0;j<m;++j)for(unsigned i=0;i<trace[j].count;++i){
        auto& t=trace[j].rows[i];t.velocity_impulse=blocks[j].r[i].appliedForce;
        if(!PxIsFinite(t.position_impulse)||!PxIsFinite(t.velocity_impulse))return D6Y_NONFINITE;
    }
    for(unsigned i=0;i<n;++i){
        auto& d=data[i];auto& y=state[i];
        y.free_linear=pack(d.linearVelocity);y.free_angular=pack(d.angularVelocity);
        y.position_state=pack(angular[i]);y.velocity_state=pack(vel[i].angularState);
        y.position_delta=pack(linear[i]);y.velocity_delta=pack(vel[i].linearVelocity);
        if(d.invMass)immediate::PxIntegrateSolverBodies(&d,&vel[i],&linear[i],&angular[i],1,s.dt);
        const auto& pose=d.body2World;
        if(!pose.isValid()||!linear[i].isFinite()||!angular[i].isFinite()||
            !d.linearVelocity.isFinite()||!d.angularVelocity.isFinite())return D6Y_NONFINITE;
        y.position_linear=pack(linear[i]);y.position_angular=pack(angular[i]);
        y.linear=pack(d.linearVelocity);y.angular=pack(d.angularVelocity);
        y.pose={pack(pose.p),{pose.q.x,pose.q.y,pose.q.z,pose.q.w}};
    }
    std::memcpy(dst,state.data(),n*sizeof *dst);
    if(m&&dstTrace)std::memcpy(dstTrace,trace.data(),m*sizeof *dstTrace);
    return D6_OK;
}
D6Status step(const D6YStep* s,uint32_t bytes,D6YState* dst,uint32_t capacity,D6YTrace* trace,uint32_t count)noexcept{
    if(!s||!dst||(!trace&&count))return D6_INVALID;
    if(bytes!=sizeof *s||s->size!=bytes)return D6_BUFFER_SIZE;
    if(s->version!=D6Y_VERSION)return D6_ABI_MISMATCH;
    if(!s->body_count||!s->bodies||(s->joint_count&&!s->joints)||!std::isnormal(s->dt)||s->dt<=0||
       !std::isfinite(1.f/s->dt)||!s->positions||!s->velocities||s->restart>1||s->dynamic_first>1)return D6_INVALID;
    if(capacity<s->body_count||(trace&&count<s->joint_count)||s->body_count>65535||s->joint_count>65535||
       s->positions>65535||s->velocities>65535)return D6_CAPACITY;
    try{return execute(*s,dst,trace);}catch(const std::bad_alloc&){return D6_CAPACITY;}catch(...){return D6_INTERNAL;}
}
}
extern "C" D6Status d6y_query(uint32_t version,uint32_t bytes,D6YApi* api){
    if(!api)return D6_INVALID;
    if(version!=D6Y_VERSION)return D6_ABI_MISMATCH;
    if(bytes!=sizeof *api)return D6_BUFFER_SIZE;
    *api={version,bytes,sizeof(D6YBody),sizeof(D6YJoint),sizeof(D6YStep),sizeof(D6YState),sizeof(D6YTrace),defaultDesc,step};
    return D6_OK;
}
