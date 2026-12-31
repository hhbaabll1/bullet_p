// Typed exceptions and transformation weights are read in the original FP32
// C++ process. The independent D6O worker is restricted to its actual public
// ABI. Its rejected step only reports the reason, prepared index and origin.
#include "btPhysXD6DriveConstraint.h"
#include "btPhysXTwoPhase.h"
#include "btBulletDynamicsCommon.h"
#include "PhysXRowResponse.h"
#include "PhysXPreprocess.h"
#define D6Drive ApiDrive22
#define D6Limit ApiLimit22
#include <d6x/original.h>
#undef D6Limit
#undef D6Drive
#include <cstdio>
#include <cstring>
#include <limits>
#include <cmath>
#include <stdexcept>
#include <string>
namespace {
namespace px=physxbridge;
using Status=px::RowResponseStatus;
using Mode=px::PreprocessMode;
using Vec=physx::PxVec3;
D6XApiV2 api{};
D6XOriginalV2 o{};
D6XHandle session=0;
FILE* responses;
FILE* maps;
int current,scenario,linear;
#define REQUIRE22(x) do{ if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" " #x); }while(0)
#define CALL22(x) do{ auto rc_=(x); if(rc_!=D6_OK)throw std::runtime_error(std::to_string(__LINE__)+" " #x " rc="+std::to_string(int(rc_))); }while(0)
struct Worker22 {
    D6XHandle w=0;
    D6OJoint j{};
    Worker22(int axis,bool second,bool mixed){
        D6OWorld cfg{};D6OBody b{};
        CALL22(o.defaults(&cfg,sizeof cfg,&b,sizeof b,&j,sizeof j));
        // Cold preparation matches the direct TwoPhaseContext. Velocity
        // restart without scaled-warm opt-in rejects before buildJacobian.
        cfg.gravity={};cfg.solver_mode=0;cfg.flags=0;
        cfg.position_iterations=4;cfg.velocity_iterations=2;cfg.iterations=6;
        CALL22(o.create(session,&cfg,sizeof cfg,&w));
        b.id=1;b.mass=1;b.inertia={1,1,1};b.mask=0;b.flags=D6O_NEVER_SLEEP;b.gyro=0;
        CALL22(o.add_body(w,&b,sizeof b));
        j.id=51;j.bodies[1]=1;j.options=D6O_SNAPSHOT|D6O_FEEDBACK;
        j.desc.preprocessing=current;j.desc.axis[axis].motion=D6_LOCKED;
        if(second)j.desc.angular_locked=1;
        if(mixed){j.desc.axis[1].motion=D6_LOCKED;j.desc.frame[1].p={1,1,0};}
        CALL22(o.add_joint(w,&j,sizeof j));
    }
    ~Worker22(){if(w && o.destroy(w))std::terminate();}
    D6Status step(){
        D6OStep t{D6X_ABI_V2,sizeof t,.03125f,.03125f,0,0};D6OStats s{};
        return o.step(w,&t,sizeof t,&s,sizeof s);
    }
    D6OResult read(){
        D6OResult r{};
        CALL22(o.result(w,j.id,&r,sizeof r));return r;
    }
    void checkRows(const btPhysXD6DriveConstraint& joint){
        CALL22(step());auto r=read();
        const auto& rows=joint.getPreparedRows();
        const auto& orig=joint.getSourceRows();
        const auto& t=joint.getRowTransform();
        REQUIRE22(r.rows_valid && r.count==unsigned(rows.count) && r.source_count==unsigned(orig.count));
        for(int k=0;k<rows.count;++k){
            REQUIRE22(r.origin[k]==t.sourceIndex[k] && r.index[k]==k);
            REQUIRE22(r.prepared[k].axis==rows.ids[k].axis && r.prepared[k].kind==unsigned(rows.ids[k].kind));
            for(int i=0;i<orig.count;++i)REQUIRE22(r.weights[k][i]==t.weights[k][i]);
        }
    }
};
void trial22(Mode m,int axis,int sample){
    current=int(m);scenario=sample;linear=axis;
    const bool second=sample==3,mixed=sample==4;
    px::TwoPhaseContext context;
    btBoxShape box(btVector3(1,1,1));
    btRigidBody a(0,nullptr,&box,btVector3(0,0,0)),b(1,nullptr,&box,btVector3(1,1,1));
    px::D6Drive p;
    p.axes[axis].motion=px::LinearMotion::Locked;p.preprocessing=m;
    if(second)p.angularLocked=1;
    if(mixed){p.axes[1].motion=px::LinearMotion::Locked;p.frame1.p=Vec(1,1,0);}
    btPhysXD6DriveConstraint joint(context,a,b,p);
    joint.buildJacobian();
    Worker22 ext(axis,second,mixed);
    if(mixed){
        ext.checkRows(joint);
        const auto& t=joint.getRowTransform();
        const auto& src=joint.getSourceRows();
        const auto& pr=joint.getPreparedRows();
        REQUIRE22(src.count==2 && pr.count==2 && t.sourceIndex[1]==1 && t.weights[1][1]==1);
        if(m==Mode::HardOrthogonalize || m==Mode::ImprovedSlerp)REQUIRE22(t.weights[1][0]!=0);
        else REQUIRE22(t.weights[1][0]==0);
        for(int k=0;k<2;++k){
            const auto& r=pr.rows[k];
            float v=t.weights[k][0],w=t.weights[k][1];
            REQUIRE22(r.linear1==src.rows[0].linear1*v+src.rows[1].linear1*w);
            REQUIRE22(r.angular1==src.rows[0].angular1*v+src.rows[1].angular1*w);
            std::fprintf(maps,"real,%d,%d,%d,%d,%d,%.9g,%.9g,regular,1\n",current,k,t.sourceIndex[k],pr.ids[k].axis,int(pr.ids[k].kind),v,w);
        }
        return;
    }
    const float value=sample==1?float(SIMD_EPSILON)*.5f:sample==2?float(SIMD_EPSILON):0.f;
    const int k=second?1:0;
    auto bad=p;
    if(second){bad.massScale.angular1=0;ext.j.desc.mass_scale.angular1=0;}
    else {bad.massScale.linear1=value;ext.j.desc.mass_scale.linear1=value;}
    const auto before=joint.getPreparedRows();
    const auto T=joint.getRowTransform();
    REQUIRE22(before.count==k+1);
    joint.setParameters(bad);CALL22(o.update(ext.w,&ext.j,sizeof ext.j));
    bool caught=false;
    try{joint.buildJacobian();}
    catch(const px::D6RowResponseError& e){
        caught=true;
        REQUIRE22(e.preparedIndex==k && e.sourceOrigin==T.sourceIndex[k]);
        REQUIRE22(e.id.axis==before.ids[k].axis && e.id.kind==before.ids[k].kind);
        REQUIRE22(e.response==value && e.status==(value==0?Status::ZeroResponseNonzeroJacobian:Status::TinyPositive));
        REQUIRE22(!std::memcmp(&before,&joint.getPreparedRows(),sizeof before));
        REQUIRE22(!std::memcmp(&T,&joint.getRowTransform(),sizeof T));
        const auto rc=ext.step();
        char message[512]{};CALL22(o.last_error(ext.w,message,sizeof message));
        if(rc!=D6_SOURCE_REJECTED || std::strcmp(message,e.what()))throw std::runtime_error("direct "+std::string(e.what())+" worker "+message+" rc="+std::to_string(int(rc)));
        const auto failed=ext.read();
        REQUIRE22(!failed.rows_valid && !failed.snapshot_valid && !failed.feedback_valid && !failed.cache_valid);
        std::fprintf(responses,"%d,%d,%d,%d,%d,%d,%d,%.9g,%s,%d,1\n",current,axis,sample,e.preparedIndex,e.sourceOrigin,e.id.axis,int(e.id.kind),double(e.response),px::rowResponseStatusName(e.status),int(rc));
        std::fflush(responses);
    }
    REQUIRE22(caught);
    joint.setParameters(p);joint.buildJacobian();
    ext.j.desc.mass_scale.linear1=1;ext.j.desc.mass_scale.angular1=1;
    CALL22(o.update(ext.w,&ext.j,sizeof ext.j));ext.checkRows(joint);
}
void related22(Mode m,float gain,int test){
    // Deliberately dependent input rows for classification. No substitute
    // production joint and no synthetic exception in this diagnostic.
    px::D6DriveRows input{},output{};
    input.count=2;
    for(int k=0;k<2;++k){
        auto& x=input.rows[k];x.linear0=x.linear1=Vec(k?gain:1,0,0);
        x.angular0=x.angular1=Vec(0);x.flags=physx::Px1DConstraintFlag::eOUTPUT_FORCE;
        x.solveHint=physx::PxConstraintSolveHint::eEQUALITY;
        x.minImpulse=-PX_MAX_F32;x.maxImpulse=PX_MAX_F32;
        x.geometricError=(k?gain:1.f)*.125f;
        input.ids[k]={k,px::D6DriveRowKind::LinearLock};
    }
    if(test==1)input.rows[1].geometricError+=.25f;
    if(test==2)input.rows[1].velocityTarget=.125f;
    px::PreprocessMass mass;mass.invMass0=1;
    px::D6RowTransform t{};
    REQUIRE22(px::preprocessD6Rows(input,mass,m,output,t));
    REQUIRE22(t.weights[1][0]==-gain && t.weights[1][1]==1 && t.sourceIndex[1]==1);
    const auto& r=output.rows[1];
    REQUIRE22(r.linear0==Vec(0) && r.linear1==Vec(0));
    auto expect=test==0?Status::ZeroJacobianSatisfiedHardEquality:(test==1?Status::ZeroJacobianInconsistentHardEquality:Status::ZeroJacobianUnsupported);
    const auto got=px::inspectRowResponse(r,0,SIMD_EPSILON);
    REQUIRE22(got==expect);
    REQUIRE22(px::inspectRowResponse(r,1,SIMD_EPSILON)==Status::Invalid);
    REQUIRE22(px::inspectRowResponse(r,std::numeric_limits<float>::quiet_NaN(),SIMD_EPSILON)==Status::Invalid);
    const auto& regular=output.rows[0];
    REQUIRE22(px::inspectRowResponse(regular,std::nextafter(float(SIMD_EPSILON),1.f),SIMD_EPSILON)==Status::Regular);
    REQUIRE22(px::inspectRowResponse(regular,0,SIMD_EPSILON)==Status::ZeroResponseNonzeroJacobian);
    std::fprintf(maps,"controlled,%d,1,%d,%d,%d,%.9g,%.9g,%s,0\n",int(m),t.sourceIndex[1],output.ids[1].axis,int(output.ids[1].kind),t.weights[1][0],t.weights[1][1],px::rowResponseStatusName(got));
}
}
int main(int argc,char** argv)try{
    static_assert(sizeof(btScalar)==4,"Original C++ bridge is FP32");
    REQUIRE22(argc==4);
    responses=std::fopen(argv[2],"wx");maps=std::fopen(argv[3],"wx");REQUIRE22(responses&&maps);
    std::fprintf(responses,"mode,linear_axis,test,prepared,origin,axis,kind,response,status,worker_rc,message_match\n");
    std::fprintf(maps,"source,mode,prepared,origin,axis,kind,t0,t1,status,worker_comparison\n");
    D6XHandle module=0;
    CALL22(d6x_query(D6X_ABI_V2,sizeof api,&api));
    CALL22(api.open(argv[1],std::strlen(argv[1]),&module));
    CALL22(api.acquire(module,D6X_ADVANCED,&session));
    CALL22(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
    for(auto m:{Mode::Legacy,Mode::SortOnly,Mode::HardOrthogonalize,Mode::ImprovedSlerp}){
        for(int a=0;a<3;++a)for(int sample=0;sample<3;++sample)trial22(m,a,sample);
        trial22(m,0,3);trial22(m,0,4);
    }
    for(auto m:{Mode::HardOrthogonalize,Mode::ImprovedSlerp})
        for(float g:{.5f,-2.f,4.f})for(int test=0;test<3;++test)related22(m,g,test);
    CALL22(api.release(session));CALL22(api.close(module));CALL22(api.can_unload());
    REQUIRE22(!std::ferror(responses)&&!std::fclose(responses));
    REQUIRE22(!std::ferror(maps)&&!std::fclose(maps));
    std::puts("ROW PASS 40 typed denials and worker retries; 8 real mapping rows, 18 controlled classifications");return 0;
}catch(const std::exception& e){std::fprintf(stderr,"mode=%d sample=%d axis=%d %s\n",current,scenario,linear,e.what());return 1;}
