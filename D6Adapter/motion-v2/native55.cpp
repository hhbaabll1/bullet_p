// Real D6O worker vs the direct Step 73 production trajectory fixture.
// The direct world never supplies state to the worker. Both advance freely.
// No SDK scene runs here. SDK disparities are measured independently.
#define main original_stored_oracle_main55
#include "PGSStoredImpulseOracleTest.cpp"
#undef main
// Keep the C typedefs distinct from the bridge names imported by the fixture.
#define D6Drive D6ApiDrive55
#define D6Limit D6ApiLimit55
#include <d6x/original.h>
#include <d6u/parameters.h>
#undef D6Limit
#undef D6Drive
#include <stdexcept>

namespace {
static_assert(sizeof(btScalar)==4 && sizeof(float)==4,"D6O is the FP32 production route");
constexpr uint32_t abi55=D6X_ABI_V2;
const char* mode55(){return storedOracleUseDelta?"stored":"native";}
void verify55(bool valid,const char* message){
    if(!valid)throw std::runtime_error(message);
}
#define CALL55(call) do { const D6Status rc55=(call); if(rc55!=D6_OK){ \
    std::fprintf(stderr,"rc=%d ",int(rc55));throw std::runtime_error(#call);} }while(0)

struct Session55 {
    D6XApiV2 api{};
    D6XOriginalV2 engine{};
    D6UParametersV2 params{};
    D6XHandle module=0,session=0;
    void open(const char* provider){
        CALL55(d6x_query(abi55,sizeof api,&api));
        CALL55(api.open(provider,uint32_t(std::strlen(provider)),&module));
        CALL55(api.acquire(module,D6X_ADVANCED,&session));
        CALL55(api.extension(session,D6X_EXT_ORIGINAL,abi55,sizeof engine,&engine));
        CALL55(api.extension(session,D6U_EXT_PARAMETERS,abi55,sizeof params,&params));
        verify55(engine.scalar_bytes==4 && params.descriptor_bytes==sizeof(D6DescV1),"bad D6O ABI");
    }
    void close(){
        CALL55(api.release(session));session=0;
        CALL55(api.close(module));module=0;
        CALL55(api.can_unload());
    }
    ~Session55(){
        if(session)api.release(session);
        if(module)api.close(module);
    }
};

D6Vec3 vector55(const PxVec3& v){return {v.x,v.y,v.z};}
D6Pose pose55(const PxTransform& p){return {vector55(p.p),{p.q.x,p.q.y,p.q.z,p.q.w}};}
// Map the fields selected by config(), retaining the provider's default angular block.
D6DescV1 describe55(D6DescV1 d,const physxbridge::D6Drive& p){
    d.frame[0]=pose55(p.frame0);d.frame[1]=pose55(p.frame1);
    d.allow_small_spring=p.allowSmallSpringCoefficients;
    d.limits_are_forces=p.limitsAreForces;
    verify55(p.preprocessing==PreprocessMode::HardOrthogonalize ||
             p.preprocessing==PreprocessMode::Legacy,"unexpected preprocessing");
    d.preprocessing=p.preprocessing==PreprocessMode::HardOrthogonalize?D6_PRE_ORTHOGONAL:D6_PRE_LEGACY;
    for(int k=0;k<3;++k){
        const auto& a=p.axes[k];auto& x=d.axis[k];
        x.motion=a.motion==LinearMotion::Locked?D6_LOCKED:
                 a.motion==LinearMotion::Limited?D6_LIMITED:D6_FREE;
        x.target_position=a.targetPosition;x.target_velocity=a.targetVelocity;
        x.lower=a.lower;x.upper=a.upper;
        x.drive={a.driveStiffness,a.driveDamping,a.forceLimit,uint32_t(a.acceleration),uint32_t(a.driveOutputForce)};
        x.limit={a.limitStiffness,a.limitDamping,a.restitution,a.bounceThreshold};
    }
    return d;
}

struct Counts55 {
    unsigned cases=0,frames=0,bodies=0,fields=0,different=0;
    double peak=0;
    void field(int body,const char* label,int axis,float direct,float observed){
        ++fields;
        verify55(std::isfinite(direct)&&std::isfinite(observed),"non-finite trajectory");
        uint32_t a=storedOracleWord(direct),b=storedOracleWord(observed);
        if(a==b)return;
        if(!different)
            std::fprintf(stderr,"D6O_FIRST mode=%s case=%d frame=%d body=%d field=%s axis=%d direct=%a (%08x) worker=%a (%08x)\n",
                mode55(),caseId,frameId,body,label,axis,double(direct),unsigned(a),double(observed),unsigned(b));
        ++different;peak=std::max(peak,std::fabs(double(direct)-double(observed)));
    }
    void vec(int body,const char* label,const btVector3& x,const D6Vec3& y){
        field(body,label,0,x.x(),y.x);field(body,label,1,x.y(),y.y);field(body,label,2,x.z(),y.z);
    }
    void compare(const World& direct,int i,const D6OState& s){
        const btRigidBody& b=*direct.bodies[i];
        verify55(s.id==uint64_t(i+1) && s.motion_valid && s.integrated &&
                 s.motion_substep==direct.context.completedFeedbackSubsteps,"invalid motion sample");
        const TwoPhaseContext::Motion* motion=nullptr;
        for(const auto& m:direct.context.motion)if(m.body==&b)motion=&m;
        verify55(motion&&motion->integrated,"direct motion missing");
        vec(i,"motion.linear",motion->linear,s.position_linear);
        vec(i,"motion.angular",motion->angular,s.position_angular);
        vec(i,"final.linear",motion->finalLinear,s.final_linear);
        vec(i,"final.angular",motion->finalAngular,s.final_angular);
        vec(i,"linear",b.getLinearVelocity(),s.linear);
        vec(i,"angular",b.getAngularVelocity(),s.angular);
        const auto& t=b.getCenterOfMassTransform();
        vec(i,"position",t.getOrigin(),s.pose.p);
        const auto q=t.getRotation();
        field(i,"orientation",0,q.x(),s.pose.q.x);field(i,"orientation",1,q.y(),s.pose.q.y);
        field(i,"orientation",2,q.z(),s.pose.q.z);field(i,"orientation",3,q.w(),s.pose.q.w);
        for(int k=0;k<3;++k)vec(i,k==0?"basis0":k==1?"basis1":"basis2",t.getBasis().getColumn(k),s.basis[k]);
        ++bodies;
    }
};
struct Worker55 {
    Session55& client;
    D6XOriginalV2& e;
    D6XHandle key=0;
    D6DescV1 desc[2]{};
    explicit Worker55(Session55& owner):client(owner),e(owner.engine){}
    ~Worker55(){
        if(key){
            char message[512]{};
            if(e.last_error(key,message,sizeof message)==D6_OK)std::fprintf(stderr,"D6O error %s\n",message);
            e.destroy(key);
        }
    }
    void create(const Config& c,const World& direct){
        D6OWorld w{};D6OBody body{};D6OJoint joint{};
        CALL55(e.defaults(&w,sizeof w,&body,sizeof body,&joint,sizeof joint));
        w.flags=uint32_t(D6O_RESTART)|(storedOracleUseDelta?uint32_t(D6O_STORED):0u);
        w.position_iterations=w.velocity_iterations=100;w.gravity={0,0,0};
        verify55(direct.context.restartPgsVelocityFromZero && !direct.context.solvePgsIslandsSeparately &&
                 direct.context.useStoredPgsImpulseDelta==storedOracleUseDelta,"direct policy");
        CALL55(e.create(client.session,&w,sizeof w,&key));
        D6OWorld live{};CALL55(e.get_world(key,&live,sizeof live));
        verify55(live.flags==w.flags && live.position_iterations==100 && live.velocity_iterations==100,
                 "D6O policy mismatch");
        for(int i=0;i<=c.count;++i){
            body.id=uint64_t(i+1);body.group=body.mask=body.gyro=0;body.flags=D6O_NEVER_SLEEP;
            body.shape=D6O_BOX;body.dimensions={.1f,.1f,.1f};
            body.mass=i?i+1.f:0.f;
            body.inertia=i?D6Vec3{i+1.f,i+2.f,i+3.f}:D6Vec3{};
            CALL55(e.add_body(key,&body,sizeof body));
        }
        const auto defaults=joint.desc;
        for(int j=0;j<c.count;++j){
            joint.id=uint64_t(101+j);joint.kind=D6O_D6;
            joint.bodies[0]=uint64_t(j+1);joint.bodies[1]=uint64_t(j+2);
            joint.disable_collision=1;joint.options=0;
            joint.desc=desc[j]=describe55(defaults,c.p[j]);
            CALL55(e.add_joint(key,&joint,sizeof joint));
        }
    }
    void advance(const Config& c,float dt,float sign){
        for(int j=0;j<c.count;++j){
            // Step 73 explicitly calls setParameters even if no value changed.
            desc[j].axis[j?1:0].target_position=c.p[j].axes[j?1:0].targetPosition;
            CALL55(client.params.set_parameters(key,uint64_t(j+101),&desc[j],sizeof desc[j]));
        }
        for(int i=1;i<=c.count;++i){
            D6OChange x{};x.version=abi55;x.size=sizeof x;x.id=uint64_t(i+1);x.action=D6O_FORCE;
            x.linear=vector55(force(i)*sign);x.angular=vector55(torque(i)*sign);
            CALL55(e.change(key,&x,sizeof x));
        }
        const D6OStep tick{abi55,sizeof tick,dt,dt,0,0};
        D6OStats stats{};CALL55(e.step(key,&tick,sizeof tick,&stats,sizeof stats));
        verify55(stats.requested==1 && stats.completed==1 && stats.total==uint64_t(frameId+1) &&
                 stats.position_phases==1 && stats.velocity_phases==1 && !stats.contacts,"D6O phase count");
    }
    void close(){CALL55(e.destroy(key));key=0;}
};

bool run55(Session55& client,bool stored){
    storedOracleUseDelta=stored;
    Counts55 m{};
    const auto groups0=storedOracleProductionGroups;
    // Same ordering, signs, angular and linear loads and step sizes as trajectory().
    for(int count:{1,2})for(int tiny:{0,1})for(int cap:{0,1})for(int forces:{0,1})
    for(int accel:{0,1})for(int pre:{0,1})for(float dt:{1.f/60,1.f/120}){
        caseId=int(m.cases);frameId=-1;
        auto c=config(count,tiny,cap!=0,forces!=0,accel!=0,pre!=0,false);
        World direct(c);
        Worker55 worker(client);worker.create(c,direct);
        for(frameId=0;frameId<240;++frameId){
            const float sign=(frameId/60)%2?-1.f:1.f;
            for(int j=0;j<count;++j)c.p[j].axes[j?1:0].targetPosition=sign*.1f;
            direct.set(c);direct.step(dt,sign);
            worker.advance(c,dt,sign);
            for(int i=1;i<=count;++i){
                D6OState s{};CALL55(worker.e.state(worker.key,uint64_t(i+1),&s,sizeof s));
                m.compare(direct,i,s);
            }
            ++m.frames;
        }
        worker.close();++m.cases;
    }
    const auto storedGroups=storedOracleProductionGroups-groups0;
    verify55(m.cases==128 && m.frames==30720 && m.bodies==46080 && m.fields==34*m.bodies,
             "incomplete trajectory matrix");
    verify55(storedGroups==(stored?30720ull:0ull),"stored-delta group count");
    std::printf("D6O_DIRECT mode=%s cases=%u frames=%u body_samples=%u fields=%u different=%u max_abs=%.17g kernel=%s stored_groups=%llu\n",
                mode55(),m.cases,m.frames,m.bodies,m.fields,m.different,m.peak,storedOracleKernelName,storedGroups);
    std::fflush(stdout);
    return !m.different;
}
}
int main(int argc,char** argv)try{
    verify55(argc==2,"usage: native55 /path/to/libD6Prep.so.1.0.0");
    Session55 client;client.open(argv[1]);
    const bool native=run55(client,false);
    const bool stored=run55(client,true);
    client.close();
    verify55(native&&stored&&!failures,"D6O direct trajectory differences or original fixture assertion");
    std::puts("D6O_DIRECT PASS");
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"D6O_DIRECT FAIL mode=%s case=%d frame=%d %s\n",mode55(),caseId,frameId,e.what());
    return 1;
}
