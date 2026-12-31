// One identical input, two independent worlds. Only the original runtime
// communicates with the frozen FP32 D6/Bullet worker. No host rows or
// coefficients are passed to it. Test phase continuation (no restart).
#include <d6k/host.h>
#include <d6x/host.hpp>
#include <d6x/original.h>
#include <btBulletDynamicsCommon.h>
#include <dlfcn.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr unsigned position=4,velocity=2;
std::string label;
#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__)); } while(0)
#define OK(x) do { const auto rc_=(x); if(rc_!=D6_OK) throw std::runtime_error(std::string(#x)+" status "+std::to_string(rc_)+" line "+std::to_string(__LINE__)); } while(0)

struct Runtime {
    D6XApiV2 api{};
    D6XHandle module=0,session=0;
    void start(D6XQueryFn query,const char* plugin) {
        CHECK(query);
        OK(query(D6X_ABI_V2,sizeof api,&api));
        OK(api.open(plugin,uint32_t(std::strlen(plugin)),&module));
        OK(api.acquire(module,D6X_ADVANCED,&session));
    }
    void stop() {
        OK(api.release(session)); OK(api.close(module)); OK(api.can_unload());
    }
};

struct Case {
    std::string name;
    D6OWorld config{};
    D6OBody body[2]{};
    D6OJoint joint{};
    D6Vec3 force[2]{},torque[2]{};
    float dt=1.f/128;
    unsigned rows=1;
    explicit Case(const D6XOriginalV2& o) {
        OK(o.defaults(&config,sizeof config,&body[1],sizeof body[1],&joint,sizeof joint));
        config.solver_mode=0;
        config.position_iterations=position;config.velocity_iterations=velocity;
        config.iterations=position+velocity;
        body[0]=body[1];body[0].id=1;body[1].id=2;
        joint.id=37;joint.bodies[1]=2;joint.disable_collision=1;
        joint.options=D6O_SNAPSHOT;
    }
};

std::vector<Case> cases(const D6XOriginalV2& o) {
    const Case base(o);
    std::vector<Case> v;
    auto add=[&](std::string name)->Case& {
        v.push_back(base);v.back().name=name;return v.back();
    };
    for (int sign : {-1,1}) {
        const std::string side=sign>0?"upper":"lower";
        for (int bounce=0;bounce<3;++bounce) {
            auto& c=add(side+(bounce==0?"_biased":bounce==1?"_bounce":"_at_threshold"));
            auto& x=c.joint.desc.axis[0];
            x.motion=D6_LIMITED;x.lower=-.25f;x.upper=.25f;
            x.limit={0,0,bounce?.5f:0.f,.5f};
            c.body[1].pose.p.x=sign*.375f;
            c.body[1].linear.x=sign*(bounce==2?.5f:2.f);
            c.rows=2;
        }
        auto& soft=add(side+"_soft");
        auto& lim=soft.joint.desc.axis[0];
        lim.motion=D6_LIMITED;lim.lower=-.25f;lim.upper=.25f;lim.limit={128,4,0,0};
        soft.body[1].pose.p.x=sign*.375f;
        soft.body[1].linear.x=sign*.25f;
    }
    {
        auto& c=add("limit_pair");
        auto& x=c.joint.desc.axis[0];
        x.motion=D6_LIMITED;x.lower=x.upper=0;
        c.body[1].linear.x=1;c.rows=2;
    }
    for (float dt : {.003f,.007f}) for (int force : {0,1}) for (int sign : {-1,1}) {
        auto& c=add(std::string(force?"force":"impulse")+(sign>0?"_plus_":"_minus_")+
                    (dt==.003f?"003":"007"));
        c.dt=dt;
        c.joint.desc.limits_are_forces=force;
        auto& x=c.joint.desc.axis[0];
        x.drive={0,100,.3f,0,1};x.target_velocity=sign*100.f;
    }
    {
        auto& c=add("zero_force_cap");
        c.joint.desc.axis[0].drive={32,8,0,0,1};
        c.joint.desc.axis[0].target_position=1;
    }
    for (unsigned accel : {0u,1u}) {
        auto& c=add(accel?"two_body_acceleration":"two_body_force_spring");
        auto& d=c.joint.desc;
        c.joint.bodies[0]=1;
        c.body[0].mass=2;c.body[0].inertia={2,4,8};
        c.body[1].mass=4;c.body[1].inertia={4,8,2};
        c.body[0].linear.x=.25f;c.body[1].linear.x=-.125f;
        c.body[0].angular.z=.5f;c.body[1].angular.z=-.5f;
        c.force[0].x=16;c.force[1].x=-32;
        c.torque[0].z=64;c.torque[1].z=-16;
        d.mass_scale={.5f,2.f,1.5f,.25f};
        d.frame[0].p.y=d.frame[1].p.y=.25f;
        d.axis[0].drive={64,16,1000,accel,1};
        d.axis[0].target_position=.125f;d.axis[0].target_velocity=-.5f;
        d.angular_config=D6_SWING_TWIST;d.twist={32,8,1000,accel,1};
        d.angular_velocity.x=.75f;c.torque[1].x=64;c.torque[0].x=-32;
        c.rows=2;
    }
    {
        auto& c=add("orthogonalized_coupled");
        auto& d=c.joint.desc;
        c.joint.bodies[0]=1;
        d.preprocessing=D6_PRE_ORTHOGONAL;
        d.axis[0].motion=D6_LOCKED;
        d.frame[0].p.y=d.frame[1].p.y=.5f;
        d.angular_locked=4;
        c.force[0].x=4;c.force[1].x=-8;c.torque[1].z=8;
        c.body[1].linear.x=.25f;c.body[1].angular.z=-.5f;
        c.rows=2;
    }
    {
        auto& c=add("slerp_scaled");
        auto& d=c.joint.desc;
        d.angular_config=D6_SLERP;
        d.preprocessing=D6_PRE_IMPROVED_SLERP;
        d.slerp={32,8,1000,1,1};d.angular_velocity={.5f,-.25f,.75f};
        d.mass_scale.angular1=.5f;c.body[1].inertia={1,2,4};
        c.torque[1]={4,-2,8};c.rows=3;
    }
    {
        auto& c=add("tiny_linear_response");
        auto& d=c.joint.desc;
        d.axis[0].motion=D6_LOCKED;d.allow_small_scaled_response=1;
        d.mass_scale.linear1=0x1p-24f; // exact even through a scale-minus-one field
        c.force[1].x=1;
    }
    {
        auto& c=add("tiny_angular_response");
        auto& d=c.joint.desc;
        d.angular_locked=1;d.allow_small_scaled_response=1;
        d.mass_scale.angular1=0x1p-23f;c.torque[1].x=-1;
    }
    {
        auto& c=add("tiny_spring");
        auto& d=c.joint.desc;
        d.allow_small_spring=1;
        d.axis[0].drive={0,0x1p-18f,1,0,1};d.axis[0].target_velocity=2;
    }
    return v;
}

D6OResult original(const Case& c,D6XHandle session,const D6XOriginalV2& o) {
    D6XHandle w=0;
    OK(o.create(session,&c.config,sizeof c.config,&w));
    D6OResult r{};
    try {
        for (unsigned i=0;i<2;++i) if (c.joint.bodies[i])
            OK(o.add_body(w,&c.body[i],sizeof c.body[i]));
        OK(o.add_joint(w,&c.joint,sizeof c.joint));
        for (unsigned i=0;i<2;++i) if (c.joint.bodies[i]) {
            D6OChange f{};f.version=D6X_ABI_V2;f.size=sizeof f;f.id=c.body[i].id;f.action=D6O_FORCE;
            f.linear=c.force[i];f.angular=c.torque[i];
            OK(o.change(w,&f,sizeof f));
        }
        D6OStep step{D6X_ABI_V2,sizeof step,c.dt,c.dt,0,0};
        D6OStats s{};
        OK(o.step(w,&step,sizeof step,&s,sizeof s));
        CHECK(s.completed==1 && s.position_phases==1 && s.velocity_phases==1);
        OK(o.result(w,c.joint.id,&r,sizeof r));
        CHECK(r.rows_valid && r.snapshot_valid && r.count==c.rows && r.snapshot_dt==c.dt);
    } catch (...) {
        char error[512]{};
        if (o.last_error(w,error,sizeof error)==D6_OK && *error)
            std::fprintf(stderr,"original worker: %s\n",error);
        o.destroy(w);throw;
    }
    OK(o.destroy(w));
    return r;
}

btVector3 vec(D6Vec3 v) { return {v.x,v.y,v.z}; }
D6KTraceV2 adapted(const Case& c,D6XHandle session,const D6XHostV2& host,const D6KHostV2& k) {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape shape(c.body[1].dimensions.x);
    btRigidBody a(c.body[0].mass,nullptr,&shape,vec(c.body[0].inertia));
    btRigidBody b(c.body[1].mass,nullptr,&shape,vec(c.body[1].inertia));
    btRigidBody* body[2]={&a,&b};
    d6x::World sim(&dispatcher,&broad,&cfg);
    sim.setGravity(vec(c.config.gravity));
    auto& info=sim.getSolverInfo();
    info.m_solverMode=0;info.m_splitImpulse=false;info.m_numIterations=position+velocity;
    info.m_leastSquaresResidualThreshold=-1;
    D6XHandle w=0,j=0;
    OK(sim.bind(w));
    D6XJointV2 q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.id=c.joint.id;q.backend=D6X_PGS;
    q.desc=c.joint.desc;
    for (unsigned i=0;i<2;++i) {
        q.actor_in_com[i]=d6::identityPose();
        q.frame_space[i]=c.joint.bodies[i]?D6X_FRAME_COM:D6X_FRAME_WORLD;
        if (!c.joint.bodies[i]) continue;
        const auto& d=c.body[i];auto& rb=*body[i];
        rb.setActivationState(DISABLE_DEACTIVATION);rb.setFlags(d.gyro);
        const btTransform at(btQuaternion(d.pose.q.x,d.pose.q.y,d.pose.q.z,d.pose.q.w),vec(d.pose.p));
        rb.setCenterOfMassTransform(at);rb.setInterpolationWorldTransform(at);
        rb.setLinearVelocity(vec(d.linear));rb.setAngularVelocity(vec(d.angular));
        sim.addRigidBody(&rb,d.group,d.mask);
        OK(sim.track(rb,q.bodies[i]));
    }
    OK(k.create(session,w,&q,sizeof q,position,&j));
    for (unsigned i=0;i<2;++i) if (q.bodies[i]) {
        body[i]->applyCentralForce(vec(c.force[i]));
        body[i]->applyTorque(vec(c.torque[i]));
    }
    D6KTraceV2 t{};
    D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,c.dt};
    OK(k.step(w,&step,sizeof step,&j,1,&t,sizeof t,1));
    OK(host.destroy(w,j));
    for (unsigned i=0;i<2;++i) if (q.bodies[i]) {
        OK(sim.untrack(q.bodies[i]));
        sim.removeRigidBody(body[i]);
    }
    OK(sim.unbind());
    return t;
}

struct Report {
    std::FILE* csv;
    unsigned rows=0,fields=0,failed=0,exact=0;
    explicit Report(const char* path):csv(std::fopen(path,"w")) {
        CHECK(csv);
        std::fprintf(csv,"case,host_bytes,dt,active,origin,kind,axis,field,worker,host,abs_error,tolerance,pass\n");
    }
    ~Report() { if (csv) std::fclose(csv); }
    void compare(const Case& c,const D6OResult& o,const D6KTraceV2& t) {
        const auto& p=t.map.plan;
        CHECK(t.map.sampled && t.map.backend==D6X_PGS && !t.map.interleaved);
        CHECK(p.active.count==o.count && p.source.count==o.source_count && p.omitted==o.omitted);
        for (unsigned i=0;i<o.count;++i) {
            ++rows;
            const auto& a=p.active.rows[i];
            const auto& b=o.prepared[i];
            const auto& r=o.diag[i];
            const auto& z=t.rows[i];
            CHECK(p.origin[i]==o.origin[i] && int32_t(p.index[i])==o.index[i]);
            CHECK(a.kind==b.kind && a.axis==b.axis && a.solve_hint==b.solve_hint && a.flags==b.flags);
            CHECK(z.ready && z.dt==c.dt && z.position_count==position && z.velocity_count==velocity);
            auto compareField=[&](const char* name,double worker,double host,double tolerance) {
                const double error=std::abs(worker-host);
                const bool pass=std::isfinite(host) && std::isfinite(worker) && error<=tolerance;
                ++fields;exact+=worker==host;
                if (!pass) {
                    if (++failed<=24) std::fprintf(stderr,"%s row %u %s original %.17g host %.17g tol %.4g\n",
                                                  c.name.c_str(),i,name,worker,host,tolerance);
                }
                std::fprintf(csv,"%s,%zu,%.17g,%u,%d,%u,%d,%s,%.17g,%.17g,%.17g,%.17g,%d\n",
                    c.name.c_str(),sizeof(btScalar),double(c.dt),i,p.origin[i],a.kind,a.axis,
                    name,worker,host,error,tolerance,int(pass));
            };
            // Frozen bridge contract for prepared fields. Never use a unit
            // absolute floor: a dropped tiny response must fail the check.
            auto prep=[&](const char* name,double worker,double host) {
                compareField(name,worker,host,2e-5*std::abs(worker)+1e-32);
            };
            prep("response",r.response,z.response);
            prep("initial_speed",r.initial_speed,z.initial_speed);
            prep("position_rhs",r.position_rhs,z.position_rhs);
            prep("velocity_rhs",r.velocity_rhs,z.velocity_rhs);
            prep("last_position_rhs",r.position_rhs,z.last_position_rhs);
            prep("last_velocity_rhs",r.velocity_rhs,z.last_velocity_rhs);
            prep("inverse_diagonal",r.inverse_diagonal,z.inverse_diagonal);
            prep("cfm",r.cfm,z.cfm);
            compareField("lower",r.lower,z.lower,0);
            compareField("upper",r.upper,z.upper,0);
            prep("position_impulse",r.position_impulse,z.position_impulse);
            prep("velocity_impulse",r.velocity_impulse,z.velocity_impulse);
            if (b.flags&D6_DRIVE_LIMIT) {
                const float scale=c.joint.desc.limits_are_forces?c.dt:1.f;
                CHECK(r.lower==b.min_impulse*scale && r.upper==b.max_impulse*scale);
            }
            if (c.name=="tiny_spring")
                CHECK(r.inverse_diagonal>0 && r.inverse_diagonal<=std::numeric_limits<float>::epsilon());
            if (c.joint.desc.allow_small_scaled_response)
                CHECK(r.response>0 && r.response<=std::numeric_limits<float>::epsilon());
        }
        CHECK(std::fflush(csv)==0);
    }
};
}

int main(int argc,char** argv) try {
    CHECK(argc==4 && argv[1][0]=='/' && argv[2][0]=='/');
    void* lib=dlopen(argv[2],RTLD_NOW|RTLD_LOCAL);
    if (!lib) throw std::runtime_error(dlerror());
    Runtime worker,local;
    worker.start(reinterpret_cast<D6XQueryFn>(dlsym(lib,D6X_ENTRY)),argv[1]);
    local.start(d6x_host_query,argv[1]);
    D6XOriginalV2 o{};D6XHostV2 host{};D6KHostV2 k{};
    OK(worker.api.extension(worker.session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
    CHECK(o.scalar_bytes==sizeof(float) && o.result_bytes==sizeof(D6OResult));
    OK(local.api.extension(local.session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(local.api.extension(local.session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    CHECK(host.scalar_bytes==sizeof(btScalar) && k.scalar_bytes==sizeof(btScalar) &&
          k.trace_bytes==sizeof(D6KTraceV2));
    const auto matrix=cases(o);
    Report report(argv[3]);
    for (const auto& c:matrix) {
        label=c.name;
        const auto r=original(c,worker.session,o);
        const auto t=adapted(c,local.session,host,k);
        report.compare(c,r,t);
    }
    local.stop();worker.stop();
    CHECK(dlclose(lib)==0);
    std::printf("ORACLE host=%zu cases=%zu rows=%u fields=%u exact=%u failed=%u\n",
                sizeof(btScalar),matrix.size(),report.rows,report.fields,report.exact,report.failed);
    return report.failed ? 1:0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"oracle %s: %s\n",label.c_str(),e.what());return 1;
}
