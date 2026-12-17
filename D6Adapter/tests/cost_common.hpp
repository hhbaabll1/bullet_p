#pragma once
// Compiled separately against each project's Bullet. No common ABI or shared
// libraries between the two executables. This test fixes the physical task,
// not the solver's internal state, row ordering or bias policy.
#include <btBulletDynamicsCommon.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>

namespace cost {
constexpr int joints=8,pre=8,frames=32,repeats=5;
constexpr btScalar dt=btScalar(1)/128;

inline void require(bool ok,const char* what) {
    if (!ok) throw std::runtime_error(what);
}

template<class W> void init(W& w) {
    w.setGravity(btVector3(0,0,0));
    auto& si=w.getSolverInfo();
    si.m_splitImpulse=false;
    si.m_solverMode&=~(SOLVER_RANDMIZE_ORDER|SOLVER_USE_WARMSTARTING);
    si.m_erp=btScalar(.2);
}
template<class W> void add(W& w,btRigidBody* body,int i) {
    require(body && body->getInvMass()==(i?1:0),"wrong body mass");
    body->setFlags(0);
    body->setCenterOfMassTransform(btTransform::getIdentity());
    if (i) body->setActivationState(DISABLE_DEACTIVATION);
    w.addRigidBody(body,0,0);
}

inline void header() {
    std::puts("impl,mode,backend,scalar_bytes,joints,warmup,frames,samples,k,pgs_iters,"
              "position_iters,velocity_iters,max_position_m,max_speed_m_s,max_link_gap_m,"
              "final_x_m,min_us,median_us,max_us,loose,strict,us1,us2,us3,us4,us5");
}

struct Errors {
    double x=0,v=0,gap=0,tip=0;
    std::array<btScalar,2*joints> last{};
    // With a fixed base, coincident frames and X locked across the chain,
    // ideal x_i and v_i are zero, independent of solver and forcing sign.
    template<class Scene> void measure(const Scene& scene) {
        require(scene.bodies[0]->getCenterOfMassPosition().isZero(),"base moved");
        double prev=0;
        for (int i=1;i<=joints;++i) {
            const auto& b=*scene.bodies[i];
            const auto& p=b.getCenterOfMassPosition();
            const auto& u=b.getLinearVelocity();
            require(std::isfinite(double(p.x())) && std::isfinite(double(u.x())) &&
                    p.y()==0 && p.z()==0 && u.y()==0 && u.z()==0 &&
                    b.getAngularVelocity().isZero(),"non-finite or off-axis solution");
            last[2*(i-1)]=p.x();
            last[2*(i-1)+1]=u.x();
            x=std::max(x,std::abs(double(p.x())));
            v=std::max(v,std::abs(double(u.x())));
            gap=std::max(gap,std::abs(double(p.x())-prev));
            prev=double(p.x());
        }
        tip=prev;
    }
    bool meets(double pos,double speed) const { return x<=pos && gap<=pos && v<=speed; }
};

template<class Scene> void advance(Scene& scene,int frame) {
    scene.bodies[joints]->applyCentralForce(btVector3((frame/8)%2?-16:16,0,0));
    scene.step();
}

template<class Factory>
void sweep(const char* impl,const char* mode,const char* backend,bool bench,Factory make) {
    const bool pgs=!std::strcmp(backend,"pgs");
    const bool tgs=!std::strcmp(backend,"tgs");
    require(pgs || tgs || !std::strcmp(backend,"two_phase"),"unrecognized solver");
    bool looseHit=false,strictHit=false;
    for (int k:{4,8,16,32,64,128}) {
        Errors error;
        {
            auto scene=make(k);
            for (int i=0;i<pre+frames;++i) {
                advance(*scene,i);
                error.measure(*scene);
            }
            scene->validate(pre+frames);
        }
        const bool loose=error.meets(.001,.05), strict=error.meets(.0001,.005);
        looseHit|=loose;
        strictHit|=strict;
        if (!bench) continue;
        std::array<double,repeats> times{};
        for (auto& elapsed:times) {
            auto scene=make(k);
            for (int i=0;i<pre;++i) advance(*scene,i);
            const auto start=std::chrono::steady_clock::now();
            for (int i=pre;i<pre+frames;++i) advance(*scene,i);
            const auto finish=std::chrono::steady_clock::now();
            elapsed=std::chrono::duration<double,std::micro>(finish-start).count()/frames;
            require(std::isfinite(elapsed) && elapsed>0,"invalid elapsed time");
            scene->validate(pre+frames);
            Errors observed;
            observed.measure(*scene);
            require(observed.last==error.last,"timed run changed terminal state");
        }
        auto sorted=times;
        std::sort(sorted.begin(),sorted.end());
        std::printf("%s,%s,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,"
                    "%.17g,%.17g,%.17g,%.17g,%.9f,%.9f,%.9f,%d,%d",
                    impl,mode,backend,int(sizeof(btScalar)),joints,pre,frames,repeats,
                    k,pgs?k:0,pgs?0:k,pgs?0:tgs?1:k,
                    error.x,error.v,error.gap,error.tip,sorted.front(),sorted[repeats/2],
                    sorted.back(),int(loose),int(strict));
        for (double t:times) std::printf(",%.9f",t);
        std::puts("");
    }
    require(looseHit && strictHit,"no qualifying solve at one or both error targets");
}
}
