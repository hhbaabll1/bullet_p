#pragma once
// Extended 1D constraints. The fixed root has one or two independently
// sliding (or twisting) children, so the impulse is known analytically.
#include <d6a/host.hpp>
#include <d6x/api.h>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <utility>
#include <vector>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#x); } } while (0)
#define OK(x) do { const auto rc_=(x); if (rc_!=D6_OK) { std::fprintf(stderr,"%s:%d status=%d ",__func__,__LINE__,int(rc_)); throw std::runtime_error(#x); } } while (0)
namespace {
using namespace d6;
using H=D6XHandle;
const btVector3 X(1,0,0),one(1,1,1),zero(0,0,0);
const btTransform I=btTransform::getIdentity();
const btScalar dt=btScalar(1)/128;
constexpr Backend tgs=Backend::TGS,pgs=Backend::PGS;
D6XApiV2 api{};
H session=0;
std::FILE* csv=nullptr;
const char* mode="init";
const char* test="init";
unsigned records=0,replays=0;

void near(btScalar value,btScalar expected) {
    if (!(btFabs(value-expected)<btScalar(4e-5))) {
        std::fprintf(stderr,"actual=%.12g expected=%.12g ",double(value),double(expected));
        throw std::runtime_error("analytic check");
    }
}

struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase bp;
    btPhysXArticulationConstraintSolver solver;
    btSphereShape sphere{btScalar(.1)};
    btRigidBody body{2,nullptr,&sphere,one};
    btPhysXArticulation tree,other;
    d6x::TreeWorld w{&dispatcher,&bp,solver,&config};
    Scene() {
        w.setGravity(zero);
        w.getSolverInfo().m_numIterations=9;
        OK(w.bind(session));
    }
    void add(btPhysXArticulation& t,int n,btScalar speed,bool turn=false,btScalar com=0) {
        btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
        links.resize(n);
        for (int i=1;i<n;++i) {
            auto& l=links[i];
            l.m_parentIndex=0;
            l.m_jointType=turn?BT_CONSTRAINT_ART_REVOLUTE:BT_CONSTRAINT_ART_PRISMATIC;
            l.m_motion[turn?BT_CONSTRAINT_TWIST:BT_CONSTRAINT_X]=BT_CONSTRAINT_FREE;
            l.m_mass=2; l.m_inertia=one*4;
            l.m_comLocalPose.setOrigin(X*com);
        }
        CHECK(t.initialize(&t==&tree?8:9,true,links).isOk());
        auto state=t.getState();
        state.m_jointVelocity[0]=speed;
        CHECK(t.setState(state).isOk());
        btPhysXArticulationTgsInput input;
        input.m_linkCfmScales.resize(n,0);
        CHECK(w.addArticulation(t,input).isOk());
    }
    Parameters lockX() {
        Parameters p;
        OK(w.defaults(p));
        OK(p.setMotion(Axis::X,Motion::Locked));
        return p;
    }
    void run(int extended=1,unsigned n=1) {
        OK(w.step(dt,n));
        CHECK(w.getArticulationStatus().isOk());
        CHECK(w.getPreparedExtendedJointRowCount()==extended);
        CHECK(!w.getPreparedRigidJointRowCount() && !w.getBulletJointRowCount() && !w.getBulletContactRowCount());
    }
    D6BatchV1 replay(H j,unsigned count) {
        // Only live bytes carry source row identity. Re-run the provider
        // on the signed COM poses that actually reached the connector.
        D6InputV1 input{};
        D6BatchV1 rows{},reference{};
        OK(w.rows(j,input,rows));
        OK(api.prepare(session,&input,sizeof input,&reference,sizeof reference,D6PREP_MAX_ROWS));
        CHECK(rows.count==count && reference.count==count);
        CHECK(!std::memcmp(&rows,&reference,offsetof(D6BatchV1,rows)+count*sizeof(D6RowV1)));
        ++replays;
        return rows;
    }
    void report(const char* stage,btScalar speed,btScalar expected,btScalar impulse,btScalar target) {
        std::fprintf(csv,"%s,%s,%s,%.12g,%.12g,%.12g,%.12g,%d,%d,%d\n",mode,test,stage,
            double(speed),double(expected),double(impulse),double(target),
            w.getPreparedExtendedJointRowCount(),w.getPreparedRigidJointRowCount(),w.getBulletJointRowCount());
        near(speed,expected);near(impulse,target);
        ++records;
    }
};

}
