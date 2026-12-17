// Run as "advanced_example /absolute/libD6Prep.so [--bench]".
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {
using namespace d6;
void check(D6Status rc) { if (rc!=D6_OK) throw std::runtime_error(statusMessage(rc)); }

void run(Module& module,int mode,bool bench) {
    const bool advanced=mode!=0,warm=mode==2;
    Session session;
    check(advanced?module.acquireAdvanced(session):module.acquire(session));
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broad;
    btSphereShape sphere(.1f);
    std::vector<std::unique_ptr<btRigidBody>> bodies;
    World world(&dispatcher,&broad,&config);
    world.setGravity(btVector3(0,0,0));
    world.getSolverInfo().m_numIterations=12;
    world.getSolverInfo().m_solverMode|=SOLVER_USE_WARMSTARTING;
    if (warm) check(world.enablePgsCache());

    Parameters p;
    check(Parameters::defaults(session,p));
    if (advanced) p.desc.preprocessing=D6_PRE_ORTHOGONAL;
    check(p.setMotion(Axis::Twist,Motion::Locked));
    check(p.setMotion(Axis::Swing1,Motion::Locked));
    check(p.setDrive(Drive::X,{0,128,16,0,1}));
    p.useForceLimits(true);
    check(p.setTarget(identityPose(),{10000,0,0},{0,0,0}));
    const int n=bench?16:1;
    const int frames=bench?128:4,repeat=bench?7:1,pre=bench?16:0;
    const btScalar dt=btScalar(1)/128;
    std::unique_ptr<Joint[]> joints(new Joint[n]);
    for (int i=0;i<n;++i) {
        bodies.emplace_back(new btRigidBody(1,nullptr,&sphere,btVector3(1,1,1)));
        auto* body=bodies.back().get();
        body->setActivationState(DISABLE_DEACTIVATION);
        world.addRigidBody(body,1,0);
        check(joints[i].create(session,world,i+1,nullptr,body,p,Backend::PGS));
    }
    auto step=[&]() {
        if (world.stepSimulation(dt,1,dt)!=1) throw std::runtime_error("step failed");
        check(world.lastStatus());
    };
    for (int i=0;i<pre;++i) step();
    std::vector<double> samples;
    for (int t=0;t<repeat;++t) {
        auto start=std::chrono::steady_clock::now();
        for (int i=0;i<frames;++i) step();
        auto end=std::chrono::steady_clock::now();
        samples.push_back(std::chrono::duration<double,std::micro>(end-start).count()/frames);
    }
    std::sort(samples.begin(),samples.end());
    unsigned seeded=0;
    const int steps=pre+repeat*frames;
    for (int i=0;i<n;++i) {
        JointInfo info;
        check(joints[i].info(info));
        if (info.prepareCalls!=uint64_t(steps) || info.completed!=uint64_t(steps) ||
            btFabs(bodies[i]->getLinearVelocity().x()-steps*16*dt)>1e-5)
            throw std::runtime_error("drive mismatch");
        if (advanced) {
            CacheInfo c;
            check(joints[i].cacheInfo(c));
            if (warm && (c.admission!=D6_REUSE_READY || c.captured!=3 || c.seeded!=1))
                { std::fprintf(stderr,"admission=%d captured=%u seeded=%u\n",c.admission,c.captured,c.seeded); throw std::runtime_error("cache mismatch"); }
            seeded+=c.seeded;
        }
        check(joints[i].destroy());
        world.removeRigidBody(bodies[i].get());
    }
    if (bench) std::printf("%s,%d,%d,%d,%d,%.6f,%.6f,%.6f,%u,%.6f\n",
        mode==0?"default":warm?"advanced_warm":"advanced_cold",n,pre,repeat,frames,
        samples.front(),samples[repeat/2],samples.back(),seeded,double(steps*16*dt));
    else std::printf("ADVANCED PASS steps=%d vx=%.3f seeded=%u\n",steps,double(steps*16*dt),seeded);
}
}

int main(int argc,char** argv) try {
    if (argc<2 || argc>3 || (argc==3 && std::strcmp(argv[2],"--bench"))) return 2;
    d6::Module module;
    check(module.open(argv[1]));
    if (argc==3) {
        std::puts("mode,joints,warmup,repeats,frames,min_us,median_us,max_us,last_seeded,vx");
        for (int mode=0;mode<3;++mode) run(module,mode,true);
    } else run(module,2,false);
    check(module.close());
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); return 1; }
