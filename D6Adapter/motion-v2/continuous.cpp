#define main step73_entry_unused
#include "PGSCoupledLimitsTest.cpp"
#undef main
#include "PxImmediateMode.h"
#include "ExtD6Joint.h"
#include "DySolverConstraint1D.h"
#include "foundation/PxFPU.h"
#include <malloc.h>

struct StateAllocator:PxConstraintAllocator{
    std::vector<void*> blocks;~StateAllocator(){for(auto p:blocks)_aligned_free(p);}
    PxU8* reserveConstraintData(PxU32 n)override{auto p=_aligned_malloc(n,16);if(!p)throw std::bad_alloc();blocks.push_back(p);return static_cast<PxU8*>(p);}
    PxU8* reserveFrictionData(PxU32 n)override{return reserveConstraintData(n);}
};
#include "foundation/PxSIMDHelpers.h"
#define D6Drive D6ApiDrive55
#define D6Limit D6ApiLimit55
#include "motion.h"
#undef D6Drive
#undef D6Limit
#include "CmUtils.h"
#include <stdexcept>
#include <cstdint>

namespace {
D6YApi api{};
void check55(bool ok,const char* text){
    if(!ok)throw std::runtime_error(text);
}
PxVec3 px55(D6Vec3 v){return {v.x,v.y,v.z};}
D6Vec3 d6(PxVec3 v){return {v.x,v.y,v.z};}
PxTransform pose55(const D6Pose& p){return PxTransform(px55(p.p),PxQuat(p.q.x,p.q.y,p.q.z,p.q.w));}
#include "fixture.inc"
struct Stats55{
    unsigned samples=0,frames=0,checks=0,bad[4]={},round=0,components=0,prepared=0,differ=0,subulp=0;
    double peaks[4]={},ratio=0,perr=0;
    void compare(float x,float y,int i){
        check55(std::isfinite(x)&&std::isfinite(y),"finite trajectory");
        const double e=std::abs(double(x)-y);peaks[i]=std::max(peaks[i],e);++checks;
        if(e>0&&++subulp==1)std::printf("FIRST difference case=%d frame=%d field=%d x=%a sdk=%a\n",caseId,frameId,i,x,y);
        if(e>2e-5&&++bad[i]==1)std::printf("FIRST exceed case=%d frame=%d field=%d x=%a sdk=%a\n",caseId,frameId,i,x,y);
    }
    void coeff(float x,float y){
        check55(std::isfinite(x)&&std::isfinite(y),"finite row");
        ++prepared;double e=std::abs(double(x)-y);
        perr=std::max(perr,e);
        if(e>0&&++differ==1)std::printf("FIRST packed diff case=%d frame=%d x=%a sdk=%a\n",caseId,frameId,x,y);
    }
};
// Independent packed reference from the actual PxD6Joint shader at identical
// input poses. It never supplies rows or states to the test path.
void inspect55(const D6YStep& s,SDKWorld& scene,const D6YTrace* traces,const D6YState* out,Stats55& stats){
    PxSolverBody v[3]{};PxSolverBodyData data[3]{};
    for(unsigned i=0;i<s.body_count;++i){
        const auto& b=s.bodies[i];
        if(!i){immediate::PxConstructStaticSolverBody(pose55(b.pose),data[0]);continue;}
        alignas(16) immediate::PxRigidBodyData in{};
        in.body2World=pose55(b.pose);in.invMass=b.inverse_mass;in.invInertia=px55(b.inverse_inertia);
        PxMat33 world;Cm::transformInertiaTensor(in.invInertia,PxMat33Padded(in.body2World.q),world);
        in.linearVelocity=px55(b.linear)+px55(b.force)*in.invMass*s.dt;
        in.angularVelocity=px55(b.angular)+(world*px55(b.torque))*s.dt;
        in.maxLinearVelocitySq=in.maxAngularVelocitySq=in.maxContactImpulse=in.maxDepenetrationVelocity=PX_MAX_F32;
        immediate::PxConstructSolverBodies(&in,data+i,1,PxVec3(0),s.dt,false);
        check55(data[i].linearVelocity==px55(out[i].free_linear)&&data[i].angularVelocity==px55(out[i].free_angular),"load order");
    }
    StateAllocator arena;
    PxSolverConstraintDesc constraints[2]{};
    PxConstraintBatchHeader traversal[2]{};
    for(unsigned j=0;j<s.joint_count;++j){
        auto* joint=static_cast<Ext::D6Joint*>(scene.joints[j]);
        Px1DConstraint raw[20]={};for(auto& r:raw){r.minImpulse=-PX_MAX_F32;r.maxImpulse=PX_MAX_F32;}
        PxVec3p offset,ca,cb;PxConstraintInvMassScale scale;
        const auto& a=data[j].body2World;const auto& b=data[j+1].body2World;
        unsigned n=joint->getPrep()(raw,offset,20,scale,joint->prepareData(),a,b,false,ca,cb);
        auto& d=constraints[j];d.bodyA=v+j;d.bodyB=v+j+1;
        d.bodyADataIndex=j;d.bodyBDataIndex=j+1;d.linkIndexA=d.linkIndexB=PxSolverConstraintDesc::RIGID_BODY;
        PxSolverConstraintPrepDesc p{};p.desc=&d;p.body0=d.bodyA;p.body1=d.bodyB;
        p.data0=data+j;p.data1=data+j+1;p.bodyFrame0=a;p.bodyFrame1=b;
        p.bodyState0=j?PxSolverConstraintPrepDesc::eDYNAMIC_BODY:PxSolverConstraintPrepDesc::eSTATIC_BODY;
        p.bodyState1=PxSolverConstraintPrepDesc::eDYNAMIC_BODY;p.rows=raw;p.numRows=n;p.invMassScales=scale;
        p.disablePreprocessing=scene.c.p[j].preprocessing==PreprocessMode::Legacy;
        p.linBreakForce=p.angBreakForce=PX_MAX_F32;p.driveLimitsAreForces=scene.c.p[j].limitsAreForces;
        p.body0WorldOffset=offset;PxConstraintBatchHeader batch{0,1,0};
        check55(immediate::PxCreateJointConstraints(&batch,1,&p,arena,nullptr,s.dt,1.f/s.dt)&&d.constraint,"reference pack");
        batch.startIndex=j;traversal[s.dynamic_first?s.joint_count-1-j:j]=batch;
        const auto* h=reinterpret_cast<Dy::SolverConstraint1DHeader*>(d.constraint);
        const auto* r=reinterpret_cast<Dy::SolverConstraint1D*>(d.constraint+sizeof(*h));
        const auto& t=traces[j];
        check55(h->count==t.count&&n==t.source_count,"row count");
        for(unsigned k=0;k<t.count;++k){
            const auto& v=t.rows[k];
            for(int u=0;u<3;++u){
                stats.coeff(px55(v.linear0)[u],r[k].lin0[u]);stats.coeff(px55(v.linear1)[u],r[k].lin1[u]);
                stats.coeff(px55(v.angular0)[u],r[k].ang0[u]);stats.coeff(px55(v.angular1)[u],r[k].ang1[u]);
            }
            stats.coeff(v.rhs,r[k].constant);stats.coeff(v.unbiased,r[k].unbiasedConstant);
            stats.coeff(v.velocity_multiplier,r[k].velMultiplier);stats.coeff(v.impulse_multiplier,r[k].impulseMultiplier);
            stats.coeff(v.lower,r[k].minImpulse);stats.coeff(v.upper,r[k].maxImpulse);
        }
    }
    for(unsigned i=1;i<s.body_count;++i){
        const auto& b=s.bodies[i];const auto& o=out[i];
        const auto& square=data[i].sqrtInvInertia;
        for(int phase=0;phase<2;++phase){
            auto dl=px55(phase?o.velocity_delta:o.position_delta),da=px55(phase?o.velocity_state:o.position_state);
            auto vl=px55(phase?o.linear:o.position_linear),va=px55(phase?o.angular:o.position_angular);
            check55(vl==data[i].linearVelocity+dl&&va==data[i].angularVelocity+square*da,"physical velocity from angular state");
            for(int k=0;k<6;++k){
                int u=k%3;
                const double base=px55(k<3?b.linear:b.angular)[u];
                PxMat33 iw;Cm::transformInertiaTensor(px55(b.inverse_inertia),PxMat33Padded(data[i].body2World.q),iw);
                double load=(k<3?px55(b.force)*b.inverse_mass:iw*px55(b.torque))[u]*s.dt;
                double value=base+load,scale=std::abs(base)+std::abs(load);
                for(unsigned j=0;j<s.joint_count;++j)for(int e=0;e<2;++e)if(j+e==i){
                    const auto& t=traces[j];
                    for(unsigned l=0;l<t.count;++l){
                        auto& r=t.rows[l];double f=(e?-1:1)*double(phase?r.velocity_impulse:r.position_impulse);
                        double term=0;
                        if(k<3)term=px55(e?r.linear1:r.linear0)[u]*f*(e?t.mass1:t.mass0);
                        else for(int z=0;z<3;++z)term+=double(square[z][u])*px55(e?r.angular1:r.angular0)[z]*f*(e?t.inertia1:t.inertia0);
                        value+=term;scale+=std::abs(term);
                    }
                }
                double diff=std::abs(double((k<3?vl:va)[u])-value);
                double ratio=diff/(4e-6*scale+1e-32);
                stats.ratio=std::max(stats.ratio,ratio);++stats.components;
                if(ratio>1&&++stats.round==1)std::printf("FIRST reconstruction case=%d frame=%d phase=%d component=%d ratio=%.9g\n",caseId,frameId,phase,k,ratio);
            }
        }
    }
    // Separate oracle, using SDK's own solver and the SDK shader. For restart,
    // retain the position snapshot, discard the mandatory final velocity sweep
    // and restart with zero deltas and zero multipliers on unbiased rows.
    PxVec3 linear[3]{},angular[3]{};
    PxSIMDGuard guard;
    immediate::PxSolveConstraints(traversal,s.joint_count,constraints,v,linear,angular,s.body_count,
        s.positions,s.restart?1:s.velocities,s.dt,1/s.dt);
    if(s.restart){
        for(unsigned i=0;i<s.body_count;++i)v[i].linearVelocity=v[i].angularState=PxVec3(0);
        for(unsigned j=0;j<s.joint_count;++j){
            auto* h=reinterpret_cast<Dy::SolverConstraint1DHeader*>(constraints[j].constraint);
            auto* rows=reinterpret_cast<Dy::SolverConstraint1D*>(constraints[j].constraint+sizeof(*h));
            for(unsigned k=0;k<h->count;++k){
                check55(rows[k].constant==rows[k].unbiasedConstant,"SDK conclusion");
                rows[k].appliedForce=0;
            }
        }
        // One position pass over already-unbiased rows plus 99 velocity passes.
        PxVec3 scratchL[3]{},scratchA[3]{};
        immediate::PxSolveConstraints(traversal,s.joint_count,constraints,v,scratchL,scratchA,
            s.body_count,1,s.velocities-1,s.dt,1/s.dt);
    }
    for(unsigned i=1;i<s.body_count;++i){
        check55(px55(out[i].position_delta)==linear[i]&&px55(out[i].position_state)==angular[i],"SDK position deltas");
        check55(px55(out[i].velocity_delta)==v[i].linearVelocity&&px55(out[i].velocity_state)==v[i].angularState,
                "SDK velocity deltas");
    }
    immediate::PxIntegrateSolverBodies(data+1,v+1,linear+1,angular+1,s.body_count-1,s.dt);
    for(unsigned i=1;i<s.body_count;++i){
        check55(px55(out[i].position_linear)==linear[i]&&px55(out[i].position_angular)==angular[i],"SDK integration velocity");
        check55(px55(out[i].linear)==data[i].linearVelocity&&px55(out[i].angular)==data[i].angularVelocity,"SDK next velocity");
        auto x=pose55(out[i].pose);
        check55(x.p==data[i].body2World.p&&x.q==data[i].body2World.q,"SDK pose");
        ++stats.samples;
    }
}
int run55(SDK& sdk,unsigned restart){
    Stats55 stats;
    int cases=0;
    for(int count:{1,2})for(int tiny:{0,1})for(int cap:{0,1})for(int forces:{0,1})
    for(int accel:{0,1})for(int pre:{0,1})for(float dt:{1.f/60,1.f/120}){
        caseId=cases++;
        auto c=config(count,tiny,cap,forces,accel,pre,false);
        SDKWorld scene(sdk,c);
        D6YBody b[3]{};D6YJoint j[2]{};D6YState v[3]{};D6YTrace t[2]{};
        b[0].pose.q.w=1;
        for(int i=1;i<=count;++i){
            b[i].pose.q.w=1;b[i].inverse_mass=1.f/(i+1.f);
            b[i].inverse_inertia={1.f/(i+1.f),1.f/(i+2.f),1.f/(i+3.f)};
        }
        D6YStep step{D6Y_VERSION,sizeof step,unsigned(count+1),unsigned(count),dt,100,100,restart,b,j,1};
        for(frameId=0;frameId<240;++frameId){
            float sign=(frameId/60)%2?-1.f:1.f;
            for(int a=0;a<count;++a){
                c.p[a].axes[a?1:0].targetPosition=sign*.1f;
                j[a]=make55(a,c.p[a]);b[a+1].force=d6(force(a+1)*sign);b[a+1].torque=d6(torque(a+1)*sign);
            }
            const auto rc=api.step(&step,sizeof step,v,3,t,2);
            if(rc)std::fprintf(stderr,"D6Y rc=%d case=%d frame=%d\n",rc,caseId,frameId);
            check55(!rc,"step");
            scene.set(c);
            inspect55(step,scene,t,v,stats);
            scene.step(dt,sign);
            for(int i=1;i<=count;++i){
                const auto* actor=scene.bodies[i];auto goal=actor->getGlobalPose();
                const auto pose=pose55(v[i].pose);
                for(int k=0;k<3;++k){
                    stats.compare(px55(v[i].linear)[k],actor->getLinearVelocity()[k],0);
                    stats.compare(px55(v[i].angular)[k],actor->getAngularVelocity()[k],1);
                    stats.compare(pose.p[k],goal.p[k],2);
                }
                auto actual=pose.q.dot(goal.q)<0?-pose.q:pose.q;
                stats.compare(actual.x,goal.q.x,3);stats.compare(actual.y,goal.q.y,3);
                stats.compare(actual.z,goal.q.z,3);stats.compare(actual.w,goal.q.w,3);
                b[i].linear=v[i].linear;b[i].angular=v[i].angular;b[i].pose=v[i].pose;
            }
            ++stats.frames;
        }
    }
    std::printf("D6Y mode=%u cases=%d frames=%u fields=%u different=%u exceed=%u/%u/%u/%u peaks=%.12g/%.12g/%.12g/%.12g packed=%u unequal=%u maxCoeff=%.12g recon=%u over=%u ratio=%.12g\n",
        restart,cases,stats.frames,stats.checks,stats.subulp,stats.bad[0],stats.bad[1],stats.bad[2],stats.bad[3],stats.peaks[0],stats.peaks[1],stats.peaks[2],stats.peaks[3],stats.prepared,stats.differ,stats.perr,stats.components,stats.round,stats.ratio);
    check55(stats.frames==30720&&cases==128&&stats.checks==599040&&stats.components==552960,"incomplete");
    std::printf("Immediate phase-matched mode=%u samples=%u different=0\n",restart,stats.samples);
    check55(stats.samples==46080,"phase sample count");
    if(!restart)return stats.round||stats.differ||stats.subulp;
    // Default PxScene does not reset the velocities. Keep this separate negative control.
    check55(stats.bad[0]==196&&stats.bad[1]==26&&!stats.bad[2]&&!stats.bad[3],"cross-mode control changed");
    return stats.round||stats.differ;
}
}
int main()try{
    SDK sdk;check55(!d6y_query(D6Y_VERSION,sizeof api,&api),"query");
    int a=run55(sdk,0),b=run55(sdk,1);
    check55(!sdk.errors.count&&!failures,"SDK errors");
    if(!a&&!b)std::puts("D6Y CONTINUOUS PASS");
    return a||b;
}catch(const std::exception& e){std::fprintf(stderr,"case=%d frame=%d %s\n",caseId,frameId,e.what());return 2;}
