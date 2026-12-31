// Exercise the production worker and the upstream world in lockstep.
// Only configuration, loads and explicit edits are shared. No state is copied
// from one trajectory into the other, including phase or cache snapshots.
#define main original_comparison_main57
#include "compare.cpp"
#undef main
#include <vector>

namespace {
enum Fixture57 { Locked57, Sorted57, Offset57, Slerp57, Scaled57,
                 Moving57, MixedMoving57, Teleport57, Switch57 };
const char* scenes57[]={"lock","sort_zero","offset_hard","slerp","scaled","moving",
                         "moving_mixed","teleport","policy"};
enum Study57 { Plain57, Observe57, Apply57, NoMixed57, NoMoving57, NoMovingMixed57 };
const char* studies57[]={"plain","observe","apply","no_mixed","no_moving","no_moving_mixed"};
FILE* file57=nullptr;
unsigned worlds57=0,steps57=0,ready57=0,moving57=0,inverse57=0,negative57=0,
         mapped57=0,plainPairs57=0,policy57=0,teleports57=0,zeroSeeds57=0,differentPhases57=0;
int active57=0;
using Track57=std::vector<float>;

struct Twin57 {
    px::TwoPhaseContext ctx;
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    px::TwoPhasePGS solver{ctx};
    px::TwoPhaseWorld world{ctx,&dispatcher,&broad,&solver,&cfg};
    btSphereShape sphere{.125f};
    btRigidBody anchor{0,nullptr,&sphere};
    btRigidBody body{1,nullptr,&sphere,btVector3(1,2,4)};
    std::unique_ptr<Joint> joint;
    External worker;
    D6OWorld settings{};
    bool added=false;
    void policy(){
        const unsigned v=settings.flags;
        ctx.positionIterations=settings.position_iterations;
        ctx.velocityIterations=settings.velocity_iterations;
        ctx.restartPgsVelocityFromZero=v&D6O_RESTART;
        ctx.warmStartPgs=v&D6O_WARM;
        ctx.allowScaledPgsWarmStart=v&D6O_SCALED;
        ctx.useStoredPgsImpulseDelta=v&D6O_STORED;
        ctx.allowMixedPreprocessCache=v&D6O_MIXED;
        ctx.allowMovingPgsWarmStart=v&D6O_MOVING;
        ctx.allowMovingMixedPgsWarmStart=v&D6O_MOVING_MIXED;
        ctx.allowPreparedRowCache=v&D6O_PREPARED;
        ctx.allowPreparedBasisChange=v&D6O_BASIS_CHANGE;
    }
    void setup(Fixture57 scene,Study57 study,bool restartOn,bool stored,bool rejectScale=false){
        label=scenes57[scene];active57=study;frame=0;
        D6OBody b{};auto& j=worker.motor;
        OK(ext.defaults(&settings,sizeof settings,&b,sizeof b,&j,sizeof j));
        const bool spin=scene==Moving57 || scene==MixedMoving57;
        const bool mixed=scene==Offset57 || scene==MixedMoving57 || scene==Slerp57;
        const bool scaled=scene==Scaled57 || scene==MixedMoving57;
        auto& flags=settings.flags;
        flags=0;settings.gravity={0,0,0};settings.solver_mode=0;
        settings.position_iterations=4;settings.velocity_iterations=2;settings.iterations=6;
        if(stored)flags|=D6O_STORED;
        if(restartOn)flags|=D6O_RESTART;
        if(study>=Apply57)flags|=D6O_WARM;
        if(scaled && !rejectScale)flags|=D6O_SCALED;
        if(mixed && study!=NoMixed57)flags|=D6O_MIXED;
        if((spin || scene==Teleport57) && study!=NoMoving57)flags|=D6O_MOVING;
        if(spin && mixed && study!=NoMovingMixed57)flags|=D6O_MOVING_MIXED;
        if(scene==Sorted57 || scene==Offset57)flags|=D6O_PREPARED|D6O_BASIS_CHANGE;
        policy();
        OK(ext.create(session,&settings,sizeof settings,&worker.key));
        world.setGravity(btVector3(0,0,0));
        auto& si=world.getSolverInfo();si.m_solverMode=0;si.m_numIterations=6;
        for(int k=0;k<2;++k){
            auto& x=k?body:anchor;
            x.setFlags(0);x.setActivationState(DISABLE_DEACTIVATION);
            x.setCenterOfMassTransform(btTransform::getIdentity());
            x.setInterpolationWorldTransform(btTransform::getIdentity());
            b.id=1+k;b.mass=k?1.f:0.f;b.inertia=k?D6Vec3{1,2,4}:D6Vec3{};
            b.group=1;b.mask=0;b.gyro=0;b.angular.z=(k&&spin)?.5f:0.f;
            x.setAngularVelocity(btVector3(0,0,b.angular.z));world.addRigidBody(&x,1,0);
            OK(ext.add_body(worker.key,&b,sizeof b));
        }
        j.id=11;j.kind=D6O_D6;j.bodies[0]=spin?2:1;j.bodies[1]=spin?1:2;
        j.disable_collision=1;j.options=D6O_SNAPSHOT|D6O_FEEDBACK;
        if(study!=Plain57)j.options|=D6O_CACHE;
        auto& d=j.desc;px::D6Drive p;
        if(scene!=Slerp57){
            p.axes[0].motion=px::LinearMotion::Locked;d.axis[0].motion=D6_LOCKED;
        }
        if(spin){p.axes[1].motion=px::LinearMotion::Locked;d.axis[1].motion=D6_LOCKED;}
        if(mixed){p.preprocessing=px::PreprocessMode::HardOrthogonalize;d.preprocessing=D6_PRE_ORTHOGONAL;}
        if(scaled){
            if(spin){p.massScale.linear0=.5f;d.mass_scale.linear0=.5f;}
            else {p.massScale.linear1=.5f;d.mass_scale.linear1=.5f;}
        }
        if(scene==Offset57){
            p.frame0.p.y=p.frame1.p.y=d.frame[0].p.y=d.frame[1].p.y=1;
            p.angularLocked=d.angular_locked=4;
        }
        if(scene==Sorted57){
            p.preprocessing=px::PreprocessMode::SortOnly;d.preprocessing=D6_PRE_SORT;
            p.axes[2].driveDamping=8;p.axes[2].forceLimit=0;p.axes[2].driveOutputForce=true;
            p.axes[2].targetVelocity=.125f;d.axis[2].drive={0,8,0,0,1};d.axis[2].target_velocity=.125f;
        }
        if(scene==Slerp57){
            p.preprocessing=px::PreprocessMode::ImprovedSlerp;d.preprocessing=D6_PRE_IMPROVED_SLERP;
            p.angularConfig=px::AngularDriveConfig::Slerp;d.angular_config=D6_SLERP;
            p.angularVelocity.x=d.angular_velocity.x=-1;
            p.slerpDrive.damping=128;p.slerpDrive.forceLimit=8;
            p.slerpDrive.acceleration=p.slerpDrive.outputForce=true;d.slerp={0,128,8,1,1};
        }
        joint.reset(new Joint(ctx,spin?body:anchor,spin?anchor:body,p));
        joint->setImpulseCacheEnabled(study!=Plain57);
        joint->setImpulseSnapshotEnabled(true);joint->setForceFeedbackEnabled(true);
        world.addConstraint(joint.get(),true);added=true;
        OK(ext.add_joint(worker.key,&j,sizeof j));++worlds57;
    }
    ~Twin57(){
        if(added)world.removeConstraint(joint.get());
        if(body.isInWorld())world.removeRigidBody(&body);
        if(anchor.isInWorld())world.removeRigidBody(&anchor);
    }
    void configure(){
        policy();OK(ext.configure(worker.key,&settings,sizeof settings));
    }
    void load(Fixture57 scene){
        D6OChange x{};x.version=D6X_ABI_V2;x.size=sizeof x;x.id=2;
        if(scene==Teleport57 && frame==3){
            x.action=D6O_POSE;x.pose.q.w=1;x.pose.p.x=.125f;
            const btTransform at(btQuaternion::getIdentity(),btVector3(.125f,0,0));
            body.setCenterOfMassTransform(at);body.setInterpolationWorldTransform(at);
            OK(ext.change(worker.key,&x,sizeof x));
        }
        x.action=D6O_FORCE;
        const float sign=frame==4?-1.f:1.f;
        x.linear.x=scene==Slerp57?0.f:sign*(4.f+frame);
        if(scene==Moving57 || scene==MixedMoving57)x.linear.y=-2*sign;
        if(scene==Offset57)x.angular.z=2*sign;
        if(scene==Slerp57)x.angular.x=8;
        body.applyCentralForce(btVector3(x.linear.x,x.linear.y,x.linear.z));
        body.applyTorque(btVector3(x.angular.x,x.angular.y,x.angular.z));
        OK(ext.change(worker.key,&x,sizeof x));
    }
    void advance(float h){
        CHECK(world.stepSimulation(h,0,h)==1);
        const D6OStep input{D6X_ABI_V2,sizeof input,h,h,0,0};
        auto& stats=worker.stats;
        OK(ext.step(worker.key,&input,sizeof input,&stats,sizeof stats));
        CHECK(stats.completed==1 && stats.total==uint64_t(frame));
        CHECK(stats.position_phases==1 && stats.velocity_phases==1);
        CHECK(ctx.completedFeedbackSubsteps==stats.total);
    }
};

void projection57(const D6OResult& r){
    for(unsigned k=0;k<r.source_count;++k){
        float p=0,v=0;
        for(unsigned i=0;i<r.count;++i){
            p+=r.weights[i][k]*r.diag[i].position_impulse;
            v+=r.weights[i][k]*r.diag[i].velocity_impulse;
        }
        same(p,r.source_position[k],"T^T position");same(v,r.source_velocity[k],"T^T velocity");
        mapped57+=2;
        if(p!=v)++differentPhases57;
    }
}
void sample57(Track57& track,const Twin57& a,const D6OResult& r){
    D6OState s{};OK(ext.state(a.worker.key,2,&s,sizeof s));
    auto vec3=[&](const D6Vec3& x){track.insert(track.end(),{x.x,x.y,x.z});};
    vec3(s.pose.p);for(const auto& col:s.basis)vec3(col);
    vec3(s.linear);vec3(s.angular);
    vec3(s.position_linear);vec3(s.position_angular);vec3(s.final_linear);vec3(s.final_angular);
    for(unsigned i=0;i<r.count;++i){
        track.push_back(r.diag[i].position_impulse);
        track.push_back(r.diag[i].velocity_impulse);
    }
}
void candidate57(const Twin57& a,const D6OResult& r,Fixture57 scene){
    Joint::ImpulseCacheReport d;
    CHECK(a.joint->tryGetImpulseCacheReport(d));
    const auto& x=d.candidate;const auto& y=r.candidate;
    CHECK(y.count==r.count && y.substep==r.cache_substep && d.substep==r.cache_substep);
    CHECK(x.positionClamped==y.position_clamped && x.velocityClamped==y.velocity_clamped);
    CHECK(x.basisInverted==bool(y.basis_inverted) && x.preparedRowsReused==bool(y.prepared_rows_reused));
    CHECK(x.preparedBasisChanged==bool(y.prepared_basis_changed) && x.movingBasisPredicted==bool(y.moving_basis_predicted));
    same(x.basisCondition,y.basis_condition,"condition");
    same(x.preparedBasisCondition,y.prepared_basis_condition,"prepared condition");
    if(scene==Moving57 || scene==MixedMoving57)CHECK(y.moving_basis_predicted);
    if(scene==Offset57 || scene==Slerp57 || scene==MixedMoving57)CHECK(y.basis_inverted);
    moving57+=y.moving_basis_predicted;inverse57+=y.basis_inverted;
    for(unsigned i=0;i<r.count;++i){
        CHECK(y.position[i]>=r.diag[i].lower && y.position[i]<=r.diag[i].upper);
        CHECK(y.velocity[i]>=r.diag[i].lower && y.velocity[i]<=r.diag[i].upper);
        if((r.position_seed_rows&(1u<<i)) && r.diag[i].lower==0 && r.diag[i].upper==0){
            CHECK(y.position[i]==0 && y.velocity[i]==0);++zeroSeeds57;
        }
    }
}

Track57 simulate57(Fixture57 scene,Study57 study,bool restartOn,bool stored){
    Twin57 a;a.setup(scene,study,restartOn,stored);
    Track57 track;unsigned admitted=0;
    const bool cache=study!=Plain57;
    float h=dt;
    for(frame=1;frame<=(scene==Switch57?20:6);++frame){
        bool switched=false,changedDt=false;
        if(scene==Switch57 && frame>=3 && frame%2){
            switch(frame){
                case 3:a.settings.flags^=D6O_RESTART;break;
                case 5:a.settings.flags^=D6O_STORED;break;
                case 7:a.settings.flags^=D6O_PREPARED;break;
                case 9:a.settings.flags^=D6O_BASIS_CHANGE;break;
                case 11:a.settings.position_iterations+=1;break;
                case 13:a.settings.velocity_iterations+=1;break;
                case 15:a.settings.flags^=D6O_WARM;break;
                case 17:a.settings.flags^=D6O_WARM;break;
                case 19:h=dt/2;changedDt=true;break;
            }
            if(!changedDt){a.configure();switched=true;}
        }
        a.load(scene);a.advance(h);
        compareBody(a.worker.key,2,a.body,a.ctx);
        compareMotor(a.worker.key,*a.joint,cache);
        D6OResult r{};OK(ext.result(a.worker.key,11,&r,sizeof r));
        CHECK(r.snapshot_valid && r.snapshot_substep==unsigned(frame));
        projection57(r);sample57(track,a,r);
        const bool admittedNow=cache && r.admission==D6_REUSE_READY;
        const unsigned mask=admittedNow && a.ctx.warmStartPgs?(1u<<r.count)-1u:0u;
        CHECK(r.position_seed_rows==mask && r.velocity_seed_rows==(a.ctx.restartPgsVelocityFromZero?mask:0u));
        if(cache){
            CHECK(r.cache_substep==unsigned(frame));
            if(study==NoMixed57){
                CHECK(r.capture==D6_REUSE_UNSUPPORTED_PREPROCESSING && r.admission==D6_REUSE_UNSUPPORTED_PREPROCESSING);
            }else{
                CHECK(r.capture==D6_REUSE_READY && r.had_history==unsigned(frame>1));
                if(frame==1)CHECK(r.admission==D6_REUSE_NO_HISTORY);
                else if(switched){CHECK(r.admission==D6_REUSE_SOLVER_POLICY_CHANGED);++policy57;}
                else if(changedDt)CHECK(r.admission==D6_REUSE_TIME_STEP_CHANGED);
                else if(scene==Teleport57 && frame==3){
                    CHECK(r.admission==D6_REUSE_EXTERNAL_POSE_CHANGED);++teleports57;
                }else if(study==NoMoving57 || study==NoMovingMixed57){
                    CHECK(r.admission==D6_REUSE_BASIS_CHANGED || r.admission==D6_REUSE_MASS_CHANGED ||
                          r.admission==D6_REUSE_UNSUPPORTED_TRANSFORM);
                }else if(scene==Switch57)CHECK(admittedNow);
            }
            if(admittedNow){candidate57(a,r,scene);++admitted;++ready57;}
            else CHECK(!r.candidate.count);
            if(study>=NoMixed57){CHECK(!admittedNow);++negative57;}
        }
        std::fprintf(file57,"%s,%s,%d,%u,%d,%d,%.9g,%u,%u,%d,%d,%u,%u,%u,%u,%u,%u,%u\n",
            label,studies57[study],frame,a.settings.flags,int(a.ctx.restartPgsVelocityFromZero),
            int(a.ctx.useStoredPgsImpulseDelta),double(h),r.count,r.had_history,cache?r.admission:-1,cache?r.capture:-1,
            r.position_seed_rows,r.velocity_seed_rows,r.candidate.basis_inverted,r.candidate.moving_basis_predicted,
            r.candidate.position_clamped,r.candidate.velocity_clamped,r.source_count);
        ++steps57;
    }
    if(study==Observe57 || study==Apply57)CHECK(admitted>0);
    a.worker.close();return track;
}
void reject57(bool restartOn,bool stored,Study57 study){
    Twin57 a;a.setup(Scaled57,study,restartOn,stored,true);
    frame=1;a.load(Scaled57);
    bool directDenied=false;
    try{a.world.stepSimulation(dt,0,dt);}catch(const std::runtime_error&){directDenied=true;}
    CHECK(directDenied);
    const D6OStep input{D6X_ABI_V2,sizeof input,dt,dt,0,0};
    auto& stats=a.worker.stats;stats.total=99;
    CHECK(ext.step(a.worker.key,&input,sizeof input,&stats,sizeof stats)==D6_SOURCE_REJECTED && stats.total==99);
    D6OResult r{};OK(ext.result(a.worker.key,11,&r,sizeof r));
    CHECK(!r.cache_valid && !r.snapshot_valid && !r.rows_valid);
    ++negative57;a.worker.close();
}
}

int main(int argc,char** argv)try{
    CHECK(argc==4);file57=std::fopen(argv[3],"wx");CHECK(file57);
    std::fprintf(file57,"fixture,study,frame,flags,restart,stored,dt,active,history,admission,capture,position_mask,velocity_mask,inverted,moving,position_clamped,velocity_clamped,source\n");
    OK(d6x_library_open(&library,argv[1]));
    OK(library.api.open(argv[2],uint32_t(std::strlen(argv[2])),&module));
    OK(library.api.acquire(module,D6X_ADVANCED,&session));
    OK(library.api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof ext,&ext));
    CHECK(ext.scalar_bytes==4 && ext.result_bytes==sizeof(D6OResult));
    for(bool stored:{false,true})for(bool restartOn:{false,true}){
        for(auto scene:{Locked57,Sorted57,Offset57,Slerp57,Scaled57,Moving57,MixedMoving57,Teleport57}){
            // Scaled groups require both warm start and scaled permission to restart.
            if(!restartOn || (scene!=Scaled57 && scene!=MixedMoving57)){
                const auto plain=simulate57(scene,Plain57,restartOn,stored);
                const auto observed=simulate57(scene,Observe57,restartOn,stored);
                CHECK(plain.size()==observed.size() && !plain.empty());
                CHECK(!std::memcmp(plain.data(),observed.data(),plain.size()*sizeof(float)));++plainPairs57;
            }
            simulate57(scene,Apply57,restartOn,stored);
        }
        simulate57(Switch57,Apply57,restartOn,stored);
        simulate57(Offset57,NoMixed57,restartOn,stored);
        simulate57(Moving57,NoMoving57,restartOn,stored);
        simulate57(MixedMoving57,NoMovingMixed57,restartOn,stored);
        reject57(restartOn,stored,Apply57);
        if(restartOn)reject57(true,stored,Observe57);
    }
    CHECK(plainPairs57==28 && steps57==680 && worlds57==110);
    CHECK(negative57==78 && policy57==32 && teleports57==8);
    CHECK(ready57 && seeds && velocitySeeds && mapped57 && inverse57 && moving57 && zeroSeeds57 && differentPhases57);
    OK(library.api.release(session));session=0;
    OK(library.api.close(module));module=0;
    OK(d6x_library_close(&library));
    CHECK(!std::ferror(file57));const auto closed=std::fclose(file57);file57=nullptr;CHECK(closed==0);
    std::printf("PAIRED PASS worlds=%u steps=%u plain_pairs=%u fields=%u ready=%u position_nonzero=%u velocity_nonzero=%u zero_seed_rows=%u mapped=%u moving=%u inverted=%u policy=%u teleports=%u negative=%u distinct_phase_totals=%u\n",
        worlds57,steps57,plainPairs57,fields,ready57,seeds,velocitySeeds,zeroSeeds57,mapped57,moving57,inverse57,policy57,teleports57,negative57,differentPhases57);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"PAIRED FAIL %s %s frame=%d worlds=%u steps=%u %s\n",
        label,studies57[active57],frame,worlds57,steps57,e.what());
    if(file57)std::fclose(file57);
    if(session)library.api.release(session);
    if(module)library.api.close(module);
    if(library.mapping)d6x_library_close(&library);
    return 1;
}
