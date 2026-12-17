// Run once with "write", then in a new process with "read" and the same file.
#include <d6adapter/checkpoint.hpp>
#include <btBulletDynamicsCommon.h>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace {
const btScalar dt=btScalar(1)/128;
const uint64_t motorId=601;

void check(D6Status status) {
    if (status!=D6_OK) throw std::runtime_error(d6::statusMessage(status));
}

void verify(const d6::Joint& motor,const btRigidBody& body,unsigned steps,bool liveFeedback) {
    d6::JointInfo info;
    std::vector<d6::ImpulseSample> samples;
    check(motor.info(info));
    check(motor.history(samples));
    if (info.id!=motorId || info.completed!=steps || samples.size()!=steps ||
        info.backend!=(steps==4?d6::Backend::PGS:d6::Backend::TGS) ||
        info.feedbackValid!=liveFeedback || info.hasLastBatch!=liveFeedback)
        throw std::runtime_error("unexpected motor state");

    // The 16 N drive stays saturated for all eight steps. Its integrated
    // impulse equals the momentum of this initially stationary 1 kg body.
    btScalar impulse=0;
    for (unsigned i=0;i<steps;++i) {
        const auto& s=samples[i];
        if (s.sequence!=i+1 || s.backend!=(i<4?d6::Backend::PGS:d6::Backend::TGS) ||
            s.dt!=dt || !(btFabs(s.linearImpulseB.x()-16*dt)<1e-5))
            throw std::runtime_error("unexpected impulse history");
        impulse+=s.linearImpulseB.x();
    }
    if (!(btFabs(body.getLinearVelocity().x()-impulse)<1e-5))
        throw std::runtime_error("body velocity does not match recorded impulses");
}

void run(const d6::Session& session,bool write,const char* file) {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broad;
    btSphereShape shape(.1f);
    btRigidBody body(1,nullptr,&shape,btVector3(1,1,1));
    d6::World world(&dispatcher,&broad,&config);
    world.setGravity(btVector3(0,0,0));
    world.setTgsIterations(8,2);
    world.addRigidBody(&body);
    const std::vector<d6::BodyBinding> bindings={{101,&body}};
    auto advance=[&]() {
        if (world.stepSimulation(4*dt,4,dt)!=4 || !world.getTgsStatus().isOk())
            throw std::runtime_error("simulation failed");
        check(world.lastStatus());
    };

    if (write) {
        d6::Parameters p;
        check(d6::Parameters::defaults(session,p));
        p.useForceLimits(true);
        check(p.setDrive(d6::Drive::X,{0,128,16,0,1}));
        check(p.setTarget(d6::identityPose(),{8,0,0},{0,0,0}));
        d6::Joint motor;
        check(motor.create(session,world,motorId,nullptr,&body,p,d6::Backend::PGS));
        check(motor.setHistoryCapacity(16));
        advance();
        verify(motor,body,4,true);
        check(d6::Checkpoint::save(file,world,bindings));
        check(motor.destroy());
    } else {
        d6::Checkpoint restored;
        check(restored.restore(file,session,world,bindings));
        auto* motor=restored.find(motorId); // Owned by restored until clear().
        if (!motor) throw std::runtime_error("missing motor");
        verify(*motor,body,4,false); // History is available before fresh solver feedback.
        check(motor->setBackend(d6::Backend::TGS));
        advance();
        verify(*motor,body,8,true);
        check(restored.clear());
    }
    const auto vx=body.getLinearVelocity().x();
    world.removeRigidBody(&body);
    std::printf("%s vx=%.8g\n",write?"checkpoint_write backend=PGS completed=4 history=4":
                "checkpoint_read backend=TGS completed=8 history=8 coldFeedback=0",double(vx));
}
}

int main(int argc,char** argv) try {
    if (argc!=4 || (std::strcmp(argv[2],"write") && std::strcmp(argv[2],"read"))) {
        std::fprintf(stderr,"Usage: checkpoint_example /absolute/libD6Prep.so write|read /path/file\n");
        return 2;
    }
    d6::Module module;
    d6::Session session;
    check(module.open(argv[1]));
    check(module.acquire(session));
    run(session,!std::strcmp(argv[2],"write"),argv[3]);
    session.reset();
    check(module.close());
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); return 1; }
