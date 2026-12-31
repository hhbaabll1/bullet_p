// Two real D6 locks, no row injection or copied solver bodies. The worker
// receives the same public inputs, including the mass, and always runs FP32.
#include <d6r/host.h>
#include <d6x/host.hpp>
#include <d6x/original.h>
#include <btBulletDynamicsCommon.h>
#include <dlfcn.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using H=D6XHandle;
constexpr float dt=1.f/128;
unsigned cases=0;
#define CHECK(expr) do { if (!(expr)) throw std::runtime_error(std::string(#expr)+" line "+std::to_string(__LINE__)); } while(0)
#define OK(expr) do { const auto code_=(expr); if(code_!=D6_OK) throw std::runtime_error(std::string(#expr)+" status "+std::to_string(code_)+" line "+std::to_string(__LINE__)); } while(0)

struct Runtime {
    D6XApiV2 api{};
    H module=0,session=0;
    void start(D6XQueryFn query,const char* plugin) {
        CHECK(query);
        OK(query(D6X_ABI_V2,sizeof api,&api));
        OK(api.open(plugin,uint32_t(std::strlen(plugin)),&module));
        OK(api.acquire(module,D6X_ADVANCED,&session));
    }
    void stop() {
        OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    }
};

// A has inverse mass and inverse inertia 1/2. The X rows act on A with
// (linear X, angular Z) = (1,1) and (1,-1), so they are orthogonal on A.
// The position sweep gives totals sign and -sign. The velocity sweep sees
// rhs - projection(A) = 0 on the first row, then subtracts sign / massB.
// That residual changes neither stored total. Only native raw accumulation
// can perturb A's exactly cancelled linear velocity. Both chosen masses and
// their reciprocals are normal, exactly representable even in the FP32 oracle.
struct Scene {
    D6OWorld world{};
    D6OBody body[2]{};
    D6OJoint joint[2]{};
    int sign,stored,scaled;
    double epsilon;
    Scene(const D6XOriginalV2& o,int direction,int useStored,int groupScale)
        :sign(direction),stored(useStored),scaled(groupScale) {
        OK(o.defaults(&world,sizeof world,&body[0],sizeof body[0],&joint[0],sizeof joint[0]));
        world.flags=stored?D6O_STORED:0;
        world.position_iterations=world.velocity_iterations=1;
        world.iterations=2;world.solver_mode=0;
        body[1]=body[0];
        body[0].id=1;body[0].mass=2;body[0].inertia={2,2,2};
        body[0].angular.z=-float(sign);
        body[1].id=2;body[1].pose.p.y=-1;
        body[1].mass=std::ldexp(1.f,std::numeric_limits<btScalar>::digits+2);
        epsilon=1./body[1].mass;
        joint[0].id=11;joint[0].bodies[0]=1;joint[0].bodies[1]=2;
        joint[0].options=D6O_SNAPSHOT;joint[0].disable_collision=1;
        joint[0].desc.axis[0].motion=D6_LOCKED;
        joint[0].desc.frame[0].p.y=-1;
        joint[1]=joint[0];joint[1].id=12;joint[1].bodies[1]=0;
        joint[1].desc.frame[0].p.y=joint[1].desc.frame[1].p.y=1;
        // Only the other D6 has a nonunit scale, on its immovable endpoint.
        // This changes group dispatch while leaving both row responses intact.
        if (scaled) joint[1].desc.mass_scale.angular1=2;
    }
};
struct Reference {
    D6OResult result[2]{};
    D6OState state[2]{};
};
Reference runWorker(const Scene& c,H session,const D6XOriginalV2& o) {
    H w=0;
    OK(o.create(session,&c.world,sizeof c.world,&w));
    Reference ref{};
    try {
        for (const auto& b:c.body) OK(o.add_body(w,&b,sizeof b));
        for (const auto& j:c.joint) OK(o.add_joint(w,&j,sizeof j));
        D6OStep step{D6X_ABI_V2,sizeof step,dt,dt,0,0};
        D6OStats stats{};
        OK(o.step(w,&step,sizeof step,&stats,sizeof stats));
        CHECK(stats.completed==1 && stats.position_phases==1 && stats.velocity_phases==1 && !stats.contacts);
        for (unsigned i=0;i<2;++i) {
            auto& row=ref.result[i];
            auto& b=ref.state[i];
            OK(o.result(w,c.joint[i].id,&row,sizeof row));
            OK(o.state(w,c.body[i].id,&b,sizeof b));
            CHECK(row.rows_valid && row.snapshot_valid && row.count==1);
            CHECK(b.motion_valid && b.integrated && b.motion_substep==1);
        }
    } catch (...) {
        char error[512]{};
        if (o.last_error(w,error,sizeof error)==D6_OK && *error)
            std::fprintf(stderr,"pair worker: %s\n",error);
        o.destroy(w);throw;
    }
    OK(o.destroy(w));
    return ref;
}

btVector3 vec(D6Vec3 v) { return {v.x,v.y,v.z}; }
void compare(const Scene& c,const Reference& ref,H session,const D6XHostV2& host,
             const D6KHostV2& k,const D6RHostV2& r,std::FILE* out) {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broad;
    btSphereShape shape(c.body[0].dimensions.x);
    btRigidBody a(c.body[0].mass,nullptr,&shape,vec(c.body[0].inertia));
    btRigidBody b(c.body[1].mass,nullptr,&shape,vec(c.body[1].inertia));
    btRigidBody* bodies[2]={&a,&b};
    d6x::World sim(&dispatcher,&broad,&cfg);
    sim.setGravity(vec(c.world.gravity));
    auto& info=sim.getSolverInfo();
    info.m_numIterations=2;info.m_solverMode=0;info.m_splitImpulse=false;
    info.m_leastSquaresResidualThreshold=-1;
    H w=0,handles[2]{},joints[2]{};
    OK(sim.bind(w));
    OK(r.set_stored(w,c.stored));
    for (unsigned i=0;i<2;++i) {
        auto& rb=*bodies[i];const auto& d=c.body[i];
        rb.setActivationState(DISABLE_DEACTIVATION);rb.setFlags(0);
        btTransform at;at.setIdentity();at.setOrigin(vec(d.pose.p));
        rb.setCenterOfMassTransform(at);rb.setInterpolationWorldTransform(at);
        rb.setAngularVelocity(vec(d.angular));
        sim.addRigidBody(&rb,d.group,d.mask);
        OK(sim.track(rb,handles[i]));
    }
    for (unsigned i=0;i<2;++i) {
        D6XJointV2 q{};
        q.version=D6X_ABI_V2;q.size=sizeof q;q.id=c.joint[i].id;q.backend=D6X_PGS;
        q.desc=c.joint[i].desc;
        for (unsigned end=0;end<2;++end) {
            const auto id=c.joint[i].bodies[end];
            q.actor_in_com[end]=d6::identityPose();
            q.frame_space[end]=id?D6X_FRAME_COM:D6X_FRAME_WORLD;
            q.bodies[end]=id?handles[id-1]:0;
        }
        OK(k.create(session,w,&q,sizeof q,1,&joints[i]));
    }
    D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,dt};
    D6KTraceV2 prepared[2]{};
    OK(k.step(w,&step,sizeof step,joints,2,prepared,sizeof prepared[0],2));
    D6RTraceV2 updates[2]{};
    btVector3 linear[2],angular[2];
    for (unsigned i=0;i<2;++i) {
        OK(r.read(w,joints[i],&updates[i],sizeof updates[i]));
        linear[i]=bodies[i]->getLinearVelocity();angular[i]=bodies[i]->getAngularVelocity();
    }
    for (auto j:joints) OK(host.destroy(w,j));
    for (unsigned i=0;i<2;++i) {
        OK(sim.untrack(handles[i]));sim.removeRigidBody(bodies[i]);
    }
    OK(sim.unbind());

    const unsigned expected=c.scaled?D6R_SCALED:(c.stored?D6R_STORED:D6R_NATIVE);
    const double delta=expected==D6R_NATIVE?-c.sign*c.epsilon:0.;
    for (unsigned i=0;i<2;++i) {
        CHECK(updates[i].count==1 && prepared[i].map.sampled && !prepared[i].map.interleaved);
        const auto& u=updates[i].rows[0];
        const auto& p=prepared[i].rows[0];
        const auto& o=ref.result[i].diag[0];
        const double impulse=i?-c.sign:c.sign;
        std::fprintf(out,"%zu,4,%d,%d,%d,%.17g,%u,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
            sizeof(btScalar),c.sign,c.stored,c.scaled,c.epsilon,i,unsigned(u.kernel),unsigned(u.calls),
            double(u.previous),double(u.total),double(u.residual),p.position_impulse,p.velocity_impulse,
            double(o.position_impulse),double(o.velocity_impulse),delta*.5,double(linear[0].x()),
            double(ref.state[0].final_linear.x),double(linear[1].x()),double(ref.state[1].final_linear.x));
        CHECK(std::fflush(out)==0);
        CHECK(p.ready && p.position_count==1 && p.velocity_count==1 && p.inverse_diagonal==1);
        CHECK(p.position_impulse==impulse && p.position_impulse==o.position_impulse);
        CHECK(p.velocity_impulse==impulse && p.velocity_impulse==o.velocity_impulse);
        CHECK(u.kernel==expected && u.calls==2);
        CHECK(u.previous==impulse && u.total==impulse && u.residual==(i?0.:delta));
    }
    for (unsigned i=0;i<2;++i) {
        const auto& s=ref.state[i];
        const double vx=i?-c.sign*c.epsilon:delta*.5;
        CHECK(s.position_linear.x==(i?vx:0.) && s.position_angular.z==0);
        CHECK(linear[i].x()==vx && linear[i].y()==0 && linear[i].z()==0 && angular[i].isZero());
        CHECK(linear[i]==vec(s.final_linear) && angular[i]==vec(s.final_angular));
        CHECK(linear[i]==vec(s.linear) && angular[i]==vec(s.angular));
    }
    ++cases;
}
}

int main(int argc,char** argv) try {
    CHECK(argc==4);
    void* lib=dlopen(argv[2],RTLD_NOW|RTLD_LOCAL);
    if (!lib) throw std::runtime_error(dlerror());
    Runtime worker,local;
    worker.start(reinterpret_cast<D6XQueryFn>(dlsym(lib,D6X_ENTRY)),argv[1]);
    local.start(d6x_host_query,argv[1]);
    D6XOriginalV2 o{};D6XHostV2 host{};D6KHostV2 k{};D6RHostV2 r{};
    OK(worker.api.extension(worker.session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof o,&o));
    CHECK(o.scalar_bytes==4);
    OK(local.api.extension(local.session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(local.api.extension(local.session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(local.api.extension(local.session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    std::FILE* out=std::fopen(argv[3],"w");CHECK(out);
    std::fprintf(out,"host_bytes,worker_bytes,sign,stored,scaled_group,inverse_mass_b,joint,kernel,calls,previous,total,residual,host_position,host_velocity,worker_position,worker_velocity,expected_vax,host_vax,worker_vax,host_vbx,worker_vbx\n");
    for (int sign:{-1,1}) for (int scaled:{0,1}) for (int stored:{0,1}) {
        Scene c(o,sign,stored,scaled);
        const auto ref=runWorker(c,worker.session,o);
        compare(c,ref,local.session,host,k,r,out);
    }
    CHECK(cases==8 && !std::ferror(out) && std::fclose(out)==0);
    local.stop();worker.stop();CHECK(dlclose(lib)==0);
    std::printf("PAIR PASS host=%zu worker=4 cases=%u rows=%u calls=%u\n",sizeof(btScalar),cases,cases*2,cases*4);
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"pair case %u: %s\n",cases,e.what());return 1;
}
