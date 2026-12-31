// Direct extended rows and ordinary rigid rows in the articulation world.
// The two long runs construct independent worlds. No scene state is replayed.
#include <d6a/host.hpp>
#include <d6x/api.h>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <BulletDynamics/Featherstone/btMultiBody.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {
using namespace d6;
using H = D6XHandle;
using d6x::TreeWorld;
constexpr unsigned steps = 10240, period = 64, ring = 37;
const btScalar dt = btScalar(1)/128;
const btVector3 zero(0,0,0), X(1,0,0), one(1,1,1);
const auto I = btTransform::getIdentity();
const char* stage = "start";
unsigned run = 0, tick = 0;
std::FILE* csv = nullptr;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"line %d ",__LINE__); throw std::runtime_error(#x); } } while (0)
#define OK(x) do { const auto rc_ = (x); if (rc_ != D6_OK) { std::fprintf(stderr,"status %d ",int(rc_)); CHECK(false && #x); } } while (0)

void near(double x, double target, double tolerance = 5e-5) {
    if (!(std::abs(x-target) <= tolerance)) {
        std::fprintf(stderr,"measured %.14g expected %.14g tolerance %.3g ",x,target,tolerance);
        throw std::runtime_error("numeric check");
    }
}

struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broadphase;
    btPhysXArticulationConstraintSolver solver;
    btSphereShape shape{btScalar(.1)};
    btRigidBody a{2,nullptr,&shape,one}, b{2,nullptr,&shape,one};
    btPhysXArticulation first, second;
    btPoint2PointConstraint pin{a,b,zero,zero};
    std::unique_ptr<btPhysXFixedConstraint> bridge;
    TreeWorld w{&dispatcher,&broadphase,solver,&config};

    explicit Scene(H session) {
        w.setGravity(zero);
        w.getSolverInfo().m_numIterations = 9;
        OK(w.bind(session));
    }
    void add(btPhysXArticulation& tree, uint64_t id, bool rotor) {
        btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
        links.resize(rotor ? 3 : 2);
        for (int i=1; i<links.size(); ++i) {
            auto& l=links[i];
            l.m_parentIndex=0;
            l.m_jointType=i==1 ? BT_CONSTRAINT_ART_PRISMATIC : BT_CONSTRAINT_ART_REVOLUTE;
            l.m_motion[i==1 ? BT_CONSTRAINT_X : BT_CONSTRAINT_TWIST]=BT_CONSTRAINT_FREE;
            l.m_mass=2;
            l.m_inertia=one*4;
        }
        CHECK(tree.initialize(id,true,links).isOk());
        // Remove both load-dependent friction and link compliance from the
        // analytical momentum balance. No gravity, damping or contact forces.
        btPhysXArticulationJointParameters jp;
        jp.m_frictionCoefficient=0;
        for (int i=1; i<links.size(); ++i) CHECK(tree.setJointParameters(i,jp,false).isOk());
        btPhysXArticulationTgsInput input;
        input.m_linkCfmScales.resize(links.size(),0);
        CHECK(w.addArticulation(tree,input).isOk());
    }
    void advance() {
        OK(w.step(dt));
        CHECK(w.getArticulationStatus().isOk() && w.getConstraintLifecycle().getStatus().isOk());
        CHECK(w.getBulletContactRowCount()==0);
    }
    JointInfo info(H joint, Backend route) {
        JointInfo v;
        OK(w.info(joint,v));
        CHECK(v.backend==route && v.feedbackValid && !v.broken && v.lastStatus==D6_OK);
        CHECK(v.prepareCalls==tick && v.completed==tick);
        for (auto vec:{v.forceA,v.forceB,v.torqueA,v.torqueB,v.hostLinearImpulse,v.hostAngularImpulse})
            CHECK(btConstraintVectorFinite(vec));
        return v;
    }
};

// Observations for mixed rows use A and B for rigid bodies, C for the link.
// Direct rows use A and B for the two trees, with no third body.
using Sample=std::array<double,17>;
void logSample(TreeWorld& w, Backend route, bool connected, const Sample& s) {
    std::fprintf(csv,"%s,%u,%u,%s,%d,%d,%d,%d,%d",stage,run,tick,route==Backend::PGS?"PGS":"TGS",
        int(connected),w.getBulletJointRowCount(),w.getPreparedRigidJointRowCount(),
        w.getPreparedExtendedJointRowCount(),w.getTgsSweepCount());
    for (double v:s) {
        CHECK(std::isfinite(v));
        std::fprintf(csv,",%.17g",v);
    }
    std::fputc('\n',csv);
}

// World -> D6 motor -> A -> native P2P -> B -> migrated Fixed -> slider.
// The negative control removes only Fixed, leaving all three masses present.
void coexist(H session, Backend route, bool connected) {
    ++run;
    tick=0;
    Scene f(session);
    auto& w=f.w;
    f.add(f.first,8,false);
    w.addRigidBody(&f.a,1,0);
    w.addRigidBody(&f.b,1,0);
    w.addConstraint(&f.pin);
    auto* view=w.getArticulationJointEndpoint(f.first,1);
    CHECK(view);
    if (connected) {
        f.bridge.reset(new btPhysXFixedConstraint(*view,f.b,I,I));
        CHECK(w.addTgsConstraint(*f.bridge).isOk());
    }
    Parameters p;
    OK(w.defaults(p));
    OK(p.setDrive(Drive::X,{0,128,16,0,1}));
    p.useForceLimits(true);
    OK(p.setTarget(identityPose(),{8,0,0},{0,0,0}));
    H motor=0;
    OK(w.create(17,{},Endpoint(&f.a),p,route,motor));
    for (tick=1; tick<=2; ++tick) {
        if (tick==2) {
            route=route==Backend::PGS ? Backend::TGS : Backend::PGS;
            OK(w.reroute(motor,route));
        }
        f.advance();
        const auto info=f.info(motor,route);
        const bool si=route==Backend::PGS;
        CHECK(w.getBulletJointRowCount()==(si?4:3));
        CHECK(w.getPreparedRigidJointRowCount()==(si?0:1));
        CHECK(w.getPreparedExtendedJointRowCount()==(connected?6:0));
        if (connected || !si) CHECK(w.getTgsSweepCount()>=5);
        const double u=f.a.getLinearVelocity().x(), v=f.b.getLinearVelocity().x();
        const double z=f.first.getState().m_jointVelocity[0];
        const double residual=2*(u+v+z)-tick*16*dt;
        near(info.forceB.x(),16);
        near(residual,0);
        CHECK(u>0 && v>0 && (connected ? z>0 : z==0));
        logSample(w,route,connected,{{16,0,u,v,z,0,0,f.a.getCenterOfMassPosition().x(),
            f.b.getCenterOfMassPosition().x(),0,0,info.forceB.x(),0,residual,0,0,0}});
    }
    OK(w.destroy(motor));
    if (connected) w.removeConstraint(f.bridge.get());
    w.removeConstraint(&f.pin);
    w.removeRigidBody(&f.b);
    w.removeRigidBody(&f.a);
    CHECK(w.removeArticulation(f.first).isOk());
}

// The +, -, + segments last 16, 32, 16 steps. Over each cycle both the
// impulse and its first time moment vanish. Reverse the driven tree on
// alternate cycles and halve the amplitude on cycles 2 and 3 of every four.
struct Load {
    bool onA;
    double force;
    explicit Load(unsigned t) : onA(((t-1)/period)%2==0) {
        const unsigned phase=(t-1)%period;
        force=(((t-1)/period)%4<2 ? 8. : 4.)*(phase<16 || phase>=48 ? 1. : -1.);
    }
    double forceB() const { return (onA ? .5 : -.5)*force; }
};

void checkRing(TreeWorld& w, H joint, bool angular, uint64_t revision) {
    std::vector<ImpulseSample> samples;
    OK(w.history(joint,samples));
    CHECK(samples.size()==std::min(tick,ring));
    unsigned sequence=tick-unsigned(samples.size());
    for (const auto& s:samples) {
        ++sequence;
        CHECK(s.sequence==sequence && s.revision==revision && s.dt==dt);
        CHECK(s.backend==Backend::TGS && !s.broken);
        const double f=Load(sequence).forceB();
        near(s.forceB.x(),angular ? 0 : f,2e-3);
        near(s.torqueB.x(),angular ? 2*f : 0,2e-3);
        near(s.linearImpulseB.x(),s.forceB.x()*dt);
        near(s.angularImpulseB.x(),s.torqueB.x()*dt);
        near(s.linearImpulseA.x(),-s.linearImpulseB.x());
        near(s.angularImpulseA.x(),-s.angularImpulseB.x());
    }
}

void direct(H session, std::vector<Sample>& reference, bool replay) {
    tick=0;
    run=replay ? 2 : 1;
    Scene f(session);
    auto& w=f.w;
    f.add(f.first,8,true);
    f.add(f.second,9,true);
    auto* a=w.getArticulationView(f.first);
    auto* b=w.getArticulationView(f.second);
    CHECK(a && b && a!=b);
    H j[2]{};
    const int objects=w.getNumCollisionObjects();
    for (int d=0; d<2; ++d) {
        Parameters p;
        OK(w.defaults(p));
        OK(p.setMotion(d ? Axis::Twist : Axis::X,Motion::Locked));
        OK(w.create(21+d,{f.first,d+1},{f.second,d+1},p,Backend::TGS,j[d]));
        OK(w.capacity(j[d],ring));
    }
    CHECK(w.getNumTgsConstraints()==2 && !w.getNumConstraints() && w.getNumCollisionObjects()==objects);
    double momentum=0, spin=0, maxGap=0, maxAngle=0, maxP=0, maxL=0, maxDrift=0, peak=0;
    for (tick=1; tick<=steps; ++tick) {
        const Load load(tick);
        auto* driven=load.onA ? a : b;
        // Bullet view index 0 is tree link 1. Apply only to the driven tree.
        driven->addLinkForce(0,X*btScalar(load.force));
        driven->addLinkTorque(1,X*btScalar(2*load.force));
        momentum+=load.force*dt;
        spin+=2*load.force*dt;
        f.advance();
        CHECK(w.getPreparedExtendedJointRowCount()==2 && !w.getBulletJointRowCount());
        CHECK(!w.getPreparedRigidJointRowCount() && w.getTgsSweepCount()>=5);
        const auto slide=f.info(j[0],Backend::TGS), turn=f.info(j[1],Backend::TGS);
        for (const auto* tree:{&f.first,&f.second}) {
            for (int k=0; k<tree->getLinkCount(); ++k) {
                const auto* link=tree->getLinkState(k);
                CHECK(link && btConstraintTransformValid(link->m_comWorld) && btConstraintTransformValid(link->m_actorWorld));
                CHECK(btConstraintVectorFinite(link->m_linearVelocity) && btConstraintVectorFinite(link->m_angularVelocity));
            }
        }
        const auto& sa=f.first.getState();
        const auto& sb=f.second.getState();
        const double va=sa.m_jointVelocity[0], vb=sb.m_jointVelocity[0];
        const double wa=sa.m_jointVelocity[1], wb=sb.m_jointVelocity[1];
        const double xa=sa.m_jointPosition[0], xb=sb.m_jointPosition[0];
        const double qa=sa.m_jointPosition[1], qb=sb.m_jointPosition[1];
        const double ep=2*(va+vb)-momentum, el=4*(wa+wb)-spin;
        const Sample s{{load.force,2*load.force,va,vb,0,wa,wb,xa,xb,qa,qb,
            slide.forceB.x(),turn.torqueB.x(),ep,el,xa-xb,qa-qb}};
        logSample(w,Backend::TGS,true,s);
        if (replay) CHECK(s==reference.at(tick-1));
        else reference.push_back(s);
        near(va,vb); near(wa,wb); near(xa,xb); near(qa,qb);
        near(ep,0,2e-4); near(el,0,2e-4);
        near(slide.forceB.x(),load.forceB(),2e-3);
        near(turn.torqueB.x(),2*load.forceB(),2e-3);
        near(slide.forceA.x(),-slide.forceB.x());
        near(turn.torqueA.x(),-turn.torqueB.x());
        peak=std::max(peak,std::abs(vb));
        maxGap=std::max(maxGap,std::abs(xa-xb)); maxAngle=std::max(maxAngle,std::abs(qa-qb));
        maxP=std::max(maxP,std::abs(ep)); maxL=std::max(maxL,std::abs(el));
        if (tick%period==0) {
            maxDrift=std::max({maxDrift,std::abs(xa),std::abs(xb),std::abs(qa),std::abs(qb)});
            CHECK(maxDrift<2e-3);
        }
        if (tick==1 || tick%ring==0 || tick==steps) {
            checkRing(w,j[0],false,slide.revision);
            checkRing(w,j[1],true,turn.revision);
        }
    }
    near(peak,.25);
    CHECK(reference.size()==steps);
    std::printf("direct run=%u steps=%u cycles=%u max_dx=%.9g max_dq=%.9g max_dp=%.9g max_dL=%.9g cycle_drift=%.9g peak_v=%.9g\n",
        run,steps,steps/period,maxGap,maxAngle,maxP,maxL,maxDrift,peak);
    for (auto handle:j) OK(w.destroy(handle));
    CHECK(!w.getNumTgsConstraints());
    CHECK(w.removeArticulation(f.second).isOk() && w.removeArticulation(f.first).isOk());
}
}

int main(int argc, char** argv) try {
    CHECK(argc==3);
    csv=std::fopen(argv[2],"w");
    CHECK(csv);
    std::fputs("case,run,step,backend,connected,bullet_rows,tgs_rigid_rows,tgs_extended_rows,tgs_sweeps,"
        "applied_fx,applied_tx,va,vb,vc,wa,wb,xa,xb,angle_a,angle_b,d6_fx_b,d6_tx_b,"
        "momentum_error,angular_momentum_error,direct_dx,direct_dq\n",csv);
    D6XApiV2 api{};
    H module=0,session=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    for (bool advanced:{false,true}) {
        OK(api.acquire(module,advanced ? unsigned(D6X_ADVANCED) : 0u,&session));
        stage=advanced ? "mixed_advanced" : "mixed_standard";
        for (bool connected:{false,true})
            for (auto route:{Backend::PGS,Backend::TGS}) coexist(session,route,connected);
        if (advanced) {
            stage="direct_advanced";
            std::vector<Sample> trace;
            trace.reserve(steps);
            direct(session,trace,false);
            direct(session,trace,true);
        }
        OK(api.release(session));
        session=0;
    }
    OK(api.close(module));
    OK(api.can_unload());
    CHECK(!std::ferror(csv));
    const int result=std::fclose(csv);
    csv=nullptr;
    CHECK(result==0);
    std::printf("TREE STABILITY PASS mixed=8 direct_runs=2 steps_per_run=%u identical_samples=%u history_capacity=%u\n",
        steps,steps,ring);
    return 0;
} catch (const std::exception& e) {
    if (csv) std::fclose(csv);
    std::fprintf(stderr,"stability %s run=%u step=%u %s\n",stage,run,tick,e.what());
    return 1;
}
