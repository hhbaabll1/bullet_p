// Compare the installed external worker with the native TwoPhasePGS bridge.
// The real SDK shader selects the seven orientations and classifies each row.
// Its separate Immediate Mode continuation is not used as the D6O oracle.
#define main old_near_reference_main
#include "PGSNearSingularTest.cpp"
#undef main
// Both the C ABI and the native C++ headers have D6Drive and D6Limit names.
#define D6Drive D6ApiDrive55
#define D6Limit D6ApiLimit55
#include <d6x/original.h>
#include <d6u/parameters.h>
#undef D6Limit
#undef D6Drive

namespace external_near {
static_assert(sizeof(btScalar)==sizeof(float),"requires original FP32 Bullet");
unsigned fields=0,solutions=0,repair=0,denials=0,small=0,contradiction=0,accepted=0;
D6XApiV2 api{};
D6XOriginalV2 worker{};
D6UParametersV2 setter{};
D6XHandle session=0;
#define VERIFY15(x) do { if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__)); } while(0)
#define CALL15(x) do { const auto rc15=(x); if(rc15!=D6_OK)throw std::runtime_error(std::string(#x)+" status "+std::to_string(rc15)); } while(0)
void same(float native,float exposed,const char* name){
    if(!std::isfinite(native)||std::memcmp(&native,&exposed,sizeof(float))){
        std::fprintf(stderr,"case=%d field=%s native=%.9g external=%.9g\n",caseId,name,double(native),double(exposed));
        throw std::runtime_error("native/external FP32 mismatch");
    }
    ++fields;
}
template<class V> void vector3(const V& v,const D6Vec3& d,const char* name){
    same(v[0],d.x,name);same(v[1],d.y,name);same(v[2],d.z,name);
}
void row(const D6DriveRows& native,const D6RowV1& d){
    VERIFY15(native.count==1 && unsigned(native.ids[0].kind)==d.kind && native.ids[0].axis==d.axis);
    const auto& r=native.rows[0];
    VERIFY15(r.flags==d.flags && r.solveHint==d.solve_hint);
    vector3(r.linear0,d.linear0,"linear0");vector3(r.angular0,d.angular0,"angular0");
    vector3(r.linear1,d.linear1,"linear1");vector3(r.angular1,d.angular1,"angular1");
    same(r.geometricError,d.geometric_error,"error");same(r.velocityTarget,d.velocity_target,"target");
    same(r.minImpulse,d.min_impulse,"lower impulse");same(r.maxImpulse,d.max_impulse,"upper impulse");
}
void describe(D6DescV1& d,const physxbridge::D6Drive& p){
    d.angular_locked=p.angularLocked;
    d.preprocessing=unsigned(p.preprocessing);
    d.omit_zero_equalities=p.omitSatisfiedZeroEqualities;
    const auto& q=p.frame1.q;
    d.frame[1].q={q.x,q.y,q.z,q.w};
}
struct World {
    D6XHandle w=0;
    D6OJoint j{};
    D6OStep tick{};
    uint64_t dynamicId=0;
    ~World(){if(w)worker.destroy(w);}
    void open(const Fixture& f){
        D6OWorld cfg{};D6OBody b{};
        CALL15(worker.defaults(&cfg,sizeof cfg,&b,sizeof b,&j,sizeof j));
        cfg.position_iterations=cfg.velocity_iterations=8;
        cfg.gravity={0,0,0};cfg.flags=D6O_RESTART;
        CALL15(worker.create(session,&cfg,sizeof cfg,&w));
        tick={D6X_ABI_V2,sizeof tick,f.dt,f.dt,0,0};
        b.group=b.mask=b.gyro=0;b.shape=D6O_BOX;b.flags=D6O_NEVER_SLEEP;b.dimensions={.1f,.1f,.1f};
        dynamicId=uint64_t(f.dynamicEnd+1);
        for(int i=0;i!=2;++i){
            b.id=j.bodies[i]=uint64_t(i+1);
            b.mass=i==f.dynamicEnd?1.f:0.f;
            const auto inertia=b.mass?f.inertia():PxVec3(0);
            b.inertia={inertia.x,inertia.y,inertia.z};
            CALL15(worker.add_body(w,&b,sizeof b));
        }
        j.kind=D6O_D6;j.id=17;j.options=D6O_FEEDBACK|D6O_SNAPSHOT;j.disable_collision=1;
        describe(j.desc,f.params());
        CALL15(worker.add_joint(w,&j,sizeof j));
    }
    void update(const physxbridge::D6Drive& parameters){
        describe(j.desc,parameters);
        CALL15(setter.set_parameters(w,j.id,&j.desc,sizeof j.desc));
    }
    void reset(){
        D6OChange c{};c.version=D6X_ABI_V2;c.size=sizeof c;c.id=dynamicId;c.pose.q.w=1;
        for(auto action:{D6O_VELOCITY,D6O_POSE,D6O_CLEAR}){
            c.action=action;CALL15(worker.change(w,&c,sizeof c));
        }
    }
    D6OResult result(){
        D6OResult r{};CALL15(worker.result(w,j.id,&r,sizeof r));return r;
    }
    D6OState state(){
        D6OState s{};CALL15(worker.state(w,dynamicId,&s,sizeof s));return s;
    }
    void step(Bridge& direct){
        direct.step();D6OStats stats{};
        CALL15(worker.step(w,&tick,sizeof tick,&stats,sizeof stats));
        VERIFY15(stats.completed==1 && stats.total==direct.context.completedFeedbackSubsteps);
        VERIFY15(stats.position_phases==1 && stats.velocity_phases==1 && !stats.contacts);
        const auto s=state();const auto r=result();
        VERIFY15(s.motion_valid && s.integrated && s.motion_substep==stats.total);
        const auto& body=*direct.bodies[direct.f.dynamicEnd];
        const TwoPhaseContext::Motion* m=nullptr;
        for(const auto& x:direct.context.motion)if(x.body==&body)m=&x;
        VERIFY15(m && m->integrated);
        vector3(m->linear,s.position_linear,"motion v");vector3(m->angular,s.position_angular,"motion w");
        vector3(m->finalLinear,s.final_linear,"final v");vector3(m->finalAngular,s.final_angular,"final w");
        vector3(body.getLinearVelocity(),s.linear,"write v");vector3(body.getAngularVelocity(),s.angular,"write w");
        const auto& pose=body.getCenterOfMassTransform();const auto q=pose.getRotation();
        vector3(pose.getOrigin(),s.pose.p,"COM");
        for(int i=0;i<3;++i)vector3(pose.getBasis().getColumn(i),s.basis[i],"basis");
        same(q.x(),s.pose.q.x,"qx");same(q.y(),s.pose.q.y,"qy");
        same(q.z(),s.pose.q.z,"qz");same(q.w(),s.pose.q.w,"qw");
        const auto& native=*direct.joint;
        VERIFY15(r.rows_valid && r.source_count==1 && r.count==1 && !r.omitted);
        VERIFY15(r.revision==native.getParameterRevision() && r.feedback_valid && r.snapshot_valid);
        row(native.getSourceRows(),r.source[0]);row(native.getPreparedRows(),r.prepared[0]);
        const auto& a=native.diagnostics[0];const auto& z=r.diag[0];
        same(a.response,z.response,"response");same(a.initialSpeed,z.initial_speed,"initial");
        same(a.positionRhs,z.position_rhs,"position rhs");same(a.velocityRhs,z.velocity_rhs,"velocity rhs");
        same(a.inverseDiagonal,z.inverse_diagonal,"inverse diagonal");same(a.cfm,z.cfm,"CFM");
        same(a.lower,z.lower,"lo");same(a.upper,z.upper,"hi");
        same(a.positionImpulse,z.position_impulse,"position impulse");same(a.velocityImpulse,z.velocity_impulse,"velocity impulse");
        btPhysXD6DriveConstraint::ForceFeedbackSnapshot fb;
        VERIFY15(native.tryGetForceFeedback(fb) && fb.substep==r.feedback.substep);
        vector3(fb.value.force,r.feedback.force,"feedback F");vector3(fb.value.torque,r.feedback.torque,"feedback T");
        D6ImpulseSnapshot hist;
        VERIFY15(native.tryGetImpulseSnapshot(hist) && hist.sourceCount==1 && hist.substep==r.snapshot_substep);
        same(hist.entries[0].positionImpulse,r.source_position[0],"position history");
        same(hist.entries[0].velocityImpulse,r.source_velocity[0],"velocity history");
        ++solutions;
    }
    void reject(Bridge& direct,RowResponseStatus expected){
        D6OStats stats{};
        bool caught=false;
        try{direct.step();}catch(const D6RowResponseError& e){
            VERIFY15(e.status==expected && e.preparedIndex==0 && e.sourceOrigin==0);
            VERIFY15(e.id.kind==D6DriveRowKind::AngularLock && e.id.axis==(direct.f.mask==4?5:4));
            const auto rc=worker.step(w,&tick,sizeof tick,&stats,sizeof stats);
            char message[512]{};
            CALL15(worker.last_error(w,message,sizeof message));
            if(rc!=D6_SOURCE_REJECTED || std::strcmp(message,e.what()))
                throw std::runtime_error("expected "+std::string(e.what())+" got "+message+" status "+std::to_string(rc));
            caught=true;
        }
        VERIFY15(caught);
        const auto r=result();const auto s=state();
        VERIFY15(!r.rows_valid && !r.feedback_valid && !r.snapshot_valid && !r.cache_valid && !s.motion_valid);
        ++denials;
    }
};
void compare(SDK& sdk,const Fixture& f,int sampleIndex){
    Bridge direct(f);Oracle sdkJoint(sdk,f);World ext;ext.open(f);
    PxVec3p offset;PxConstraintInvMassScale scale;physxbridge::D6Drive normalized;
    const auto sdkRow=sdkJoint.source(f.params(),offset,scale,&normalized);
    const auto expected=classification(sdkRow,f);
    D6DriveRows rows{};
    VERIFY15(prepareD6Drive(normalized,PxTransform(PxIdentity),PxTransform(PxIdentity),rows) && rows.count==1);
    compareRows(rows.rows[0],sdkRow);
    VERIFY15(classification(rows.rows[0],f)==expected);
    D6UPreviewV2 preview{};
    CALL15(setter.preview(ext.w,ext.j.id,&ext.j.desc,sizeof ext.j.desc,&preview,sizeof preview));
    VERIFY15(preview.count==1 && preview.revision==1);
    row(rows,preview.rows[0]);
    if(sampleIndex==2)VERIFY15(expected==RowResponseStatus::TinyPositive);
    if(sampleIndex==3)VERIFY15(expected==RowResponseStatus::Regular);
    if(expected==RowResponseStatus::Regular){
        ext.step(direct);++accepted;
    }else{
        if(expected==RowResponseStatus::TinyPositive)++small;
        else{VERIFY15(expected==RowResponseStatus::ZeroJacobianInconsistentHardEquality);++contradiction;}
        const auto valid=healthy(f.mask,f.mode,f.omit);
        direct.joint->setParameters(valid);ext.update(valid);ext.step(direct);
        direct.resetBodies();ext.reset();direct.joint->setParameters(f.params());ext.update(f.params());
        ext.reject(direct,expected);
        direct.resetBodies();ext.reset();direct.joint->setParameters(valid);ext.update(valid);ext.step(direct);
        Bridge clone(f);clone.resetBodies();clone.joint->setParameters(valid);clone.step();
        compareRetry(direct,clone);++repair;
    }
    VERIFY15(!failures && !sdk.errors.count);
    std::printf("D6O_near,%d,%u,%d,%d,%d,%d,%.9g,%d,%s\n",caseId,f.mask,f.dynamicEnd,f.inertiaKind,
                int(f.mode),int(f.omit),double(f.dt),sampleIndex,rowResponseStatusName(expected));
    CALL15(worker.destroy(ext.w));ext.w=0;
}
void matrix(SDK& sdk){
    for(unsigned mask:{4u,2u})for(int end:{1,0})for(int inertia:{0,1}){
        Fixture base;base.mask=mask;base.dynamicEnd=end;base.inertiaKind=inertia;
        const auto orientations=samples(sdk,base);
        VERIFY15(orientations.size()==7);
        for(auto mode:{PreprocessMode::Legacy,PreprocessMode::SortOnly,PreprocessMode::HardOrthogonalize,PreprocessMode::ImprovedSlerp})
            for(bool omit:{false,true})for(float dt:{1.f/60,.003f})for(int sample=0;sample<7;++sample){
                auto f=base;f.mode=mode;f.omit=omit;f.dt=dt;f.q=orientations[sample];
                compare(sdk,f,sample);++caseId;
            }
    }
    VERIFY15(caseId==896 && accepted+denials==896 && denials==small+contradiction && repair==denials);
    VERIFY15(accepted && small && contradiction && solutions==accepted+2*repair && !failures && !sdk.errors.count);
}
}
int main(int argc,char** argv)try{
    using namespace external_near;
    VERIFY15(argc==2);
    D6XHandle module=0;
    CALL15(d6x_query(D6X_ABI_V2,sizeof api,&api));
    CALL15(api.open(argv[1],uint32_t(std::strlen(argv[1])),&module));
    CALL15(api.acquire(module,D6X_ADVANCED,&session));
    CALL15(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof worker,&worker));
    CALL15(api.extension(session,D6U_EXT_PARAMETERS,D6X_ABI_V2,sizeof setter,&setter));
    {SDK sdk;matrix(sdk);}
    CALL15(api.release(session));CALL15(api.close(module));CALL15(api.can_unload());
    std::printf("NEAR_D6O PASS cases=%d regular=%u tiny=%u zero=%u rejected=%u retries=%u solves=%u exact_fields=%u\n",
        caseId,accepted,small,contradiction,denials,repair,solutions,fields);
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"NEAR_D6O case=%d %s\n",caseId,e.what());return 1;}
