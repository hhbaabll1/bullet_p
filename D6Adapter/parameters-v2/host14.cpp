// Step 14. Exercise the production World, dispatch and mixed solver hooks.
#define main fp13_four_orig_main
#include "four.cpp"
#undef main
#include <d6b/host.h>
#include <limits>
#include "domain.hpp"

namespace {
D6BHostV2 setter14{};
int activeCase=-1;
unsigned rejected14=0,live14=0;
std::vector<domain14::Case> domain;
unsigned npos=0,nneg=0,npolicy=0;
template<class T> bool identical14(const T& a,const T& b){
    return std::memcmp(&a,&b,sizeof(T))==0;
}
D6XJointV2 config14(World& f){
    D6XJointV2 d{};
    OK(host.get(f.w,f.j,&d,sizeof d));
    return d;
}
D6XJointInfoV2 info14(World& f){
    D6XJointInfoV2 s{};
    OK(host.info(f.w,f.j,&s,sizeof s));
    return s;
}
D6Quat unit14(D6Quat q){
    const float r=1.f/std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
    return {q.x*r,q.y*r,q.z*r,q.w*r};
}
// Deliberately pick a sane input whose second FP32 normalization changes bits.
D6Quat input14(){
    for(int i=300;i<=320;++i){
        const D6Quat q{float(i)/1000.f,0,0,.946f};
        const auto t=unit14(q);
        if(std::abs(std::sqrt(q.x*q.x+q.w*q.w)-1.f)>.001f &&
           !identical14(t,unit14(t)))return q;
    }
    throw std::runtime_error("unable to construct normalization witness");
}
Log bodies14(World& f){
    Log state;
    auto add=[&](const btVector3& v){for(int k=0;k<3;++k)state.push_back(v[k]);};
    for(auto* b:f.body){
        auto pose=[&](const btTransform& tr){
            add(tr.getOrigin());for(int k=0;k<3;++k)add(tr.getBasis()[k]);
        };
        pose(b->getCenterOfMassTransform());pose(b->getInterpolationWorldTransform());
        add(b->getLinearVelocity());add(b->getAngularVelocity());
        add(b->getTotalForce());add(b->getTotalTorque());
        state.push_back(double(b->getActivationState()));
    }
    state.push_back(f.owner->internalGetAppliedImpulse());
    return state;
}
struct Sample14{
    D6XJointV2 d{};
    D6XJointInfoV2 info{};
    D6BSampleV2 built{};
    D6CReportV2 c{};
    D6CSnapshotV2 snapshot{};
    D6WTraceV2 w{};
    D6VTraceV2 v{};
    Log bodies;
    explicit Sample14(World& f):d(config14(f)),info(info14(f)),bodies(bodies14(f)){
        CHECK(info.batch_valid && info.feedback_valid && !info.broken);
        OK(setter14.sample(f.w,f.j,D6X_LAST_BATCH,&built,sizeof built));
        CHECK(built.revision==info.revision && built.batch.count==1);
        OK(cache.report(f.w,f.j,&c,sizeof c));
        OK(cache.snapshot(f.w,f.j,&snapshot,sizeof snapshot));
        OK(warm.read(f.w,f.j,&w,sizeof w));
        CHECK(c.capture==D6_REUSE_READY && w.capture==c.capture && w.count==1);
        CHECK(c.route==unsigned(route) && c.backend==d.backend && w.policy==unsigned(policy));
        const auto rc=motion.read(f.w,f.j,&v,sizeof v);
        CHECK(rc==(isPGS()?D6_OK:D6X_NO_SAMPLE));
    }
    void unchanged(World& f) const {
        const Sample14 after(f);
        CHECK(identical14(d,after.d));CHECK(identical14(info,after.info));
        CHECK(identical14(built,after.built));CHECK(identical14(c,after.c));
        CHECK(identical14(snapshot,after.snapshot));CHECK(identical14(w,after.w));
        CHECK(identical14(v,after.v));CHECK(bodies==after.bodies);
        CHECK(f.sim.getConstraintBackend(f.owner)==(isPGS()?BT_CONSTRAINT_BACKEND_BULLET:BT_CONSTRAINT_BACKEND_PHYSX_TGS));
    }
};
void bad14(D6XJointV2& z,int n){
    auto& d=z.desc;
    const float inf=std::numeric_limits<float>::infinity();
    const float nan=std::numeric_limits<float>::quiet_NaN();
    const float big=std::numeric_limits<float>::max();
    // Also request legitimate changes, so partial commits are observable.
    d.axis[0].target_velocity=-2.f;
    d.frame[1].p.x=.03125f;
    switch(n){
        case 0:d.frame[0].q={0,0,0,0};break;
        case 1:d.frame[1].q.w=1.1f;break;
        case 2:d.angular_target.z=nan;break;
        case 3:d.frame[1].p.z=inf;break;
        case 4:d.axis[2].motion=3;break;
        case 5:d.angular_locked=1;d.angular_limited=1;break;
        case 6:d.axis[0].lower=1;d.axis[0].upper=-1;break;
        case 7:d.axis[1].lower=-big;d.axis[1].upper=big;break;
        case 8:d.axis[1].lower=d.axis[1].upper=.2f;d.axis[1].limit.restitution=.25f;break;
        case 9:d.distance=0;break;
        case 10:d.tolerance_length=0;break;
        case 11:d.twist_lower=d.twist_upper;break;
        case 12:d.pyramid_y_lower=d.pyramid_y_upper;break;
        case 13:d.swing_y=0;break;
        case 14:d.axis[0].drive.stiffness=-1;break;
        case 15:d.slerp.force_limit=-1;break;
        case 16:d.swing1.damping=inf;break;
        case 17:d.mass_scale.angular1=-1;break;
        case 18:d.angular_velocity.y=nan;break;
        case 19:d.preprocessing=99;break;
        case 20:z.frame_space[0]=99;break;
        case 21:z.backend=99;break;
        case 22:z.id+=1;break;
        case 23:z.actor_in_com[1].p.z=.25f;break;
        case 24:z.backend=isPGS()?D6X_TGS:D6X_PGS;d.axis[2].drive.force_limit=-1;break;
        case 25:d.extended_limits=1;d.distance_limit.restitution=2;break;
        default:throw std::runtime_error("unknown rejection case");
    }
}
void checkCreate14(World& f){
    auto d=f.d;d.id+=500;
    H j=0;const int count=f.sim.getNumConstraints();
    d.desc.frame[0].q.w=.995f;
    CHECK(host.create(session,f.w,&d,sizeof d,&j)!=D6_OK && !j);
    CHECK(f.sim.getNumConstraints()==count);
    d.desc.frame[0].q.w=0;
    CHECK(rows.create(session,f.w,&d,sizeof d,0,policy,&j)!=D6_OK && !j);
    CHECK(f.sim.getNumConstraints()==count);
    d.desc.frame[0].q=input14();
    OK(rows.create(session,f.w,&d,sizeof d,0,policy,&j));
    D6XJointV2 value{};OK(host.get(f.w,j,&value,sizeof value));
    CHECK(identical14(value.desc.frame[0].q,unit14(d.desc.frame[0].q)));
    OK(host.destroy(f.w,j));CHECK(f.sim.getNumConstraints()==count);
}
void accept14(World& f){
    const auto before=info14(f);
    auto d=config14(f);
    d.desc.axis[0].target_velocity=-1.125f;
    const auto raw=input14(),norm=unit14(raw);
    d.desc.frame[0].q=d.desc.frame[1].q=d.desc.angular_target=raw;
    const auto submitted=d;
    OK(host.update(f.w,f.j,&d,sizeof d));
    CHECK(identical14(d,submitted));
    const auto now=info14(f);
    CHECK(now.revision==before.revision+1 && now.completed==before.completed);
    CHECK(now.backend==before.backend && !now.feedback_valid && !now.batch_valid);
    const auto stored=config14(f);
    CHECK(identical14(stored.desc.frame[0].q,norm));
    CHECK(identical14(stored.desc.frame[1].q,norm));
    CHECK(identical14(stored.desc.angular_target,norm));
    CHECK(stored.desc.axis[0].target_velocity==-1.125f);
    D6BSampleV2 b{};b.revision=987;
    const auto rc=setter14.sample(f.w,f.j,D6X_LAST_BATCH,&b,sizeof b);
    CHECK(rc==D6X_NO_SAMPLE && b.revision==987);
    D6WTraceV2 w{};D6VTraceV2 v{};D6CSnapshotV2 s{};D6CReportV2 c{};
    CHECK(warm.read(f.w,f.j,&w,sizeof w)==D6X_NO_SAMPLE);
    CHECK(cache.snapshot(f.w,f.j,&s,sizeof s)==D6X_NO_SAMPLE);
    CHECK(cache.report(f.w,f.j,&c,sizeof c)==D6X_NO_SAMPLE);
    CHECK(motion.read(f.w,f.j,&v,sizeof v)==D6X_NO_SAMPLE);
}
Log exercise14(bool inject){
    World f;
    checkCreate14(f);
    Log result;
    for(stepNo=1;stepNo<=5;++stepNo){
        if(stepNo==4)accept14(f);
        f.a.applyCentralForce(btVector3(.0625*stepNo,0,0));
        if(stepNo==3 && inject){
            const Sample14 saved(f);
            CHECK(saved.w.position_seed_rows==1);
            for(activeCase=0;activeCase<26;++activeCase){
                auto invalid=saved.d;bad14(invalid,activeCase);
                const auto submitted=invalid;
                const auto rc=host.update(f.w,f.j,&invalid,sizeof invalid);
                CHECK(rc!=D6_OK);
                CHECK(identical14(invalid,submitted));
                saved.unchanged(f);++rejected14;
            }
            // Check the public prepared-row creator and the hot update
            // on every policy, including native-float TGS arithmetic.
            for(const auto& x:domain){
                auto next=saved.d;next.desc=x.desc;
                auto create=next;create.id+=777;
                H probe=0;
                const int n=f.sim.getNumConstraints();
                const auto rc=rows.create(session,f.w,&create,sizeof create,0,policy,&probe);
                if(rc==D6_OK)OK(host.destroy(f.w,probe));else CHECK(!probe);
                CHECK(f.sim.getNumConstraints()==n);
                if(x.name=="pair_reduction_1"){
                    CHECK(rc==D6_UNSUPPORTED);
                    CHECK(host.update(f.w,f.j,&next,sizeof next)==D6_UNSUPPORTED);
                    ++npolicy;
                }else if(x.accept){
                    if(rc!=D6_OK)std::fprintf(stderr,"D6J create %s rc=%d\n",x.name.c_str(),rc);
                    CHECK(rc==D6_OK);++npos;
                }else{
                    CHECK(rc==D6_INVALID || rc==D6_SOURCE_REJECTED || rc==D6_UNSUPPORTED);
                    CHECK(host.update(f.w,f.j,&next,sizeof next)!=D6_OK);
                    ++nneg;
                }
                saved.unchanged(f);
            }
            activeCase=-1;
        }
        Driver driver{f.w};
        driver.opt.flags=D6T_NATIVE|D6T_WARM;
        if(isPGS())driver.opt.flags|=D6T_RESTART;
        if(route==3)driver.opt.flags|=D6T_INTERLEAVED;
        Watch hook;hook.external=f.owner;hook.point=&f.point;hook.fixed=&f.fixed;
        const int n=btRunWithSolverHooks(f.sim,hook,Driver::run,&driver);
        OK(driver.rc);CHECK(n==1 && f.sim.getTgsStatus().isOk());
        CHECK(f.sim.getInterleavedIterationCount()==(cross()?N:0));
        CHECK(f.sim.getTgsPreparedRowCount()==(physx()?6+int(!isPGS()):0));
        CHECK(hook.events.size()==size_t(2*N*(cross()?2:1)));
        for(int k=0;k<3;++k){
            const int count=k==0?1:k==1?(bullet()?3:0):(physx()?6:0);
            CHECK(hook.prepared[k]==count && hook.written[k]==count);
        }
        const Sample14 live(f);
        CHECK(live.info.completed==unsigned(stepNo));
        const bool hot=stepNo!=1 && stepNo!=4;
        CHECK(live.w.position_seed_rows==unsigned(hot));
        CHECK(live.w.velocity_seed_rows==unsigned(hot&&isPGS()));
        if(hot)CHECK(live.w.admission==D6_REUSE_READY);
        if(stepNo==4){
            CHECK(live.w.admission!=D6_REUSE_READY);
            CHECK(live.built.input.desc.axis[0].target_velocity==-1.125f);
        }
        if(stepNo==1){
            CHECK(std::abs(live.info.force[1][0])>1.e-5);
            if(bullet())CHECK(std::abs(f.fb.m_appliedForceBodyB.x())>1.e-5);
            if(physx())CHECK(std::abs(f.fixed.getPhysXTgsFeedback().m_forceB.x())>1.e-5);
        }
        for(const auto& h:hook.events){
            result.push_back(h.mask);
            for(auto v:h.j)result.push_back(v);
            for(auto v:h.v)result.push_back(v);
            for(auto v:h.body)result.push_back(v);
        }
        result.insert(result.end(),live.bodies.begin(),live.bodies.end());
        for(int i=0;i<2;++i)for(int j=0;j<3;++j){
            result.push_back(live.info.force[i][j]);result.push_back(live.info.torque[i][j]);
        }
        for(int i=0;i<2;++i){
            result.push_back(live.w.seed[i][0]);result.push_back(live.w.active[i+1][0]);
        }
        result.push_back(double(live.info.revision));
        result.push_back(double(live.info.prepare_calls));
        ++live14;
    }
    f.close();
    return result;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==2);
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    GET(X,host);GET(J,rows);GET(C,cache);GET(W,warm);GET(V,motion);GET(Z,spatial);
    OK(api.extension(session,D6B_EXT_HOST,D6X_ABI_V2,sizeof setter14,&setter14));
    D6InputV1 base{};OK(api.defaults(session,&base,sizeof base));
    domain=domain14::cases(base.desc);
    int pairs=0;
    control=2;reverseMode=shapeMode=offset=0;
    for(route=1;route<=4;++route)for(policy=1;policy<=3;++policy)
    for(mathMode=0;mathMode<=int(physx());++mathMode){
        const Log plain=exercise14(false);
        const Log guarded=exercise14(true);
        CHECK(!plain.empty() && plain.size()==guarded.size());
        CHECK(!std::memcmp(plain.data(),guarded.data(),plain.size()*sizeof(double)));
        std::printf("HOST14 route=%d policy=%d native_float=%d rejection=26 cold_hot=PASS continuation=exact\n",route,policy,mathMode);
        ++pairs;
    }
    CHECK(pairs==21 && live14==210 && rejected14==546);
    CHECK(npos==21*127 && nneg==21*253 && npolicy==21);
    std::printf("D6J domain created=%u rejected=%u unsupported=%u\n",npos,nneg,npolicy);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    std::printf("HOST14 PASS pairs=%d live=%u rejected=%u\n",pairs,live14,rejected14);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"HOST14 route=%d policy=%d native_float=%d step=%d case=%d: %s\n",route,policy,mathMode,stepNo,activeCase,e.what());
    return 1;
}
