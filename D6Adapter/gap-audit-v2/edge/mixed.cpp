// A physical mixed row with preparedIndex != sourceOrigin.
// The failing T is reconstructed from the actual raw D6 and frozen
// preprocessing routine. No earlier getRowTransform() is treated as failed T.
#define main row_probe_main
#include "rows.cpp"
#undef main
namespace {
void mixed22(Mode mode,float arm,float scale,FILE* data){
    current=int(mode);
    px::TwoPhaseContext context;
    btBoxShape box(btVector3(1,1,1));
    btRigidBody a(0,nullptr,&box,btVector3(0,0,0)),b(1,nullptr,&box,btVector3(1,1,1));
    px::D6Drive p;
    p.axes[0].motion=px::LinearMotion::Locked;
    p.axes[1].motion=px::LinearMotion::Limited;
    p.axes[1].lower=-.5f;p.axes[1].upper=.5f;
    p.preprocessing=mode;p.angularLocked=2;
    p.frame0.p.z=p.frame1.p.z=arm;
    btPhysXD6DriveConstraint joint(context,a,b,p);
    joint.buildJacobian();
    const auto before=joint.getPreparedRows();const auto saved=joint.getRowTransform();
    REQUIRE22(before.count==4);
    Worker22 ext(0,false,false);
    auto& d=ext.j.desc;
    d.angular_locked=2;d.frame[0].p.z=d.frame[1].p.z=arm;
    d.axis[1].motion=D6_LIMITED;d.axis[1].lower=-.5f;d.axis[1].upper=.5f;
    auto bad=p;bad.massScale.linear1=scale;d.mass_scale.linear1=scale;
    px::D6DriveRows source{},prepared{};px::D6RowTransform T{};
    const physx::PxTransform identity(physx::PxIdentity);
    REQUIRE22(px::prepareD6Drive(bad,identity,identity,source));
    px::PreprocessMass mass;mass.invMass1=1;mass.sqrtInvInertia1=physx::PxMat33(physx::PxIdentity);
    mass.scales=bad.massScale;
    REQUIRE22(px::preprocessD6Rows(source,mass,mode,prepared,T));
    REQUIRE22(source.count==4 && prepared.count==4 && T.sourceIndex[0]==2 && T.sourceIndex[1]==3);
    const auto& r=prepared.rows[1];const auto* weights=T.weights[1];
    REQUIRE22(weights[0]==0 && weights[1]==0 && weights[2]==arm && weights[3]==1);
    REQUIRE22(source.ids[2].kind==px::D6DriveRowKind::AngularLock && source.ids[2].axis==4);
    REQUIRE22(source.ids[3].kind==px::D6DriveRowKind::LinearLock && source.ids[3].axis==0);
    REQUIRE22(r.angular1==Vec(0) && r.linear1==Vec(1,0,0));
    REQUIRE22(r.angular1==source.rows[2].angular1*weights[2]+source.rows[3].angular1*weights[3]);
    REQUIRE22(r.linear1==source.rows[2].linear1*weights[2]+source.rows[3].linear1*weights[3]);
    joint.setParameters(bad);
    CALL22(o.update(ext.w,&ext.j,sizeof ext.j));
    bool caught=false;
    try{joint.buildJacobian();}
    catch(const px::D6RowResponseError& err){
        caught=true;
        REQUIRE22(err.preparedIndex==1 && err.sourceOrigin==3);
        REQUIRE22(err.id.axis==0 && err.id.kind==px::D6DriveRowKind::LinearLock && err.response==scale);
        REQUIRE22(err.status==(scale==0?Status::ZeroResponseNonzeroJacobian:Status::TinyPositive));
        REQUIRE22(!std::memcmp(&before,&joint.getPreparedRows(),sizeof before));
        REQUIRE22(!std::memcmp(&saved,&joint.getRowTransform(),sizeof saved));
        const auto rc=ext.step();char message[512]{};
        CALL22(o.last_error(ext.w,message,sizeof message));
        if(rc!=D6_SOURCE_REJECTED || std::strcmp(message,err.what()))throw std::runtime_error("direct "+std::string(err.what())+" worker "+message);
        auto failed=ext.read();
        REQUIRE22(!failed.rows_valid && !failed.cache_valid && !failed.feedback_valid && !failed.snapshot_valid);
        joint.setParameters(p);joint.buildJacobian();
        d.mass_scale.linear1=1;CALL22(o.update(ext.w,&ext.j,sizeof ext.j));
        ext.checkRows(joint);
        std::fprintf(data,"%d,%.9g,%d,%d,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%s,%d,1\n",current,
            arm,err.preparedIndex,err.sourceOrigin,err.id.axis,int(err.id.kind),weights[0],weights[1],weights[2],
            weights[3],err.response,px::rowResponseStatusName(err.status),int(rc));
        std::fflush(data);
    }
    REQUIRE22(caught);
}
}
int main(int argc,char** argv)try{
    REQUIRE22(argc==3);
    FILE* data=std::fopen(argv[2],"wx");REQUIRE22(data);
    std::fprintf(data,"mode,arm,prepared,origin,axis,kind,w0,w1,w2,w3,response,status,worker_rc,healthy_retry\n");
    D6XHandle module=0;
    CALL22(d6x_query(D6X_ABI_V2,sizeof api,&api));
    CALL22(api.open(argv[1],std::strlen(argv[1]),&module));
    CALL22(api.acquire(module,D6X_ADVANCED,&session));
    CALL22(api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
    for(auto m:{Mode::HardOrthogonalize,Mode::ImprovedSlerp})
        for(float z:{-2.f,-1.f,-.5f,.5f,1.f,2.f})
            for(float v:{0.f,float(SIMD_EPSILON)*.5f,float(SIMD_EPSILON)})mixed22(m,z,v,data);
    CALL22(api.release(session));CALL22(api.close(module));CALL22(api.can_unload());
    REQUIRE22(!std::ferror(data)&&!std::fclose(data));
    std::puts("MIXED ROW PASS 36 real failures and healthy retries");return 0;
}catch(const std::exception& e){std::fprintf(stderr,"mode=%d %s\n",current,e.what());return 1;}
