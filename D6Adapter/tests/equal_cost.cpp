// Same analytic task and timing protocol as the standalone TwoPhasePGS run.
// No original D6 classes or solver objects are linked into this program.
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btGeneric6DofSpring2Constraint.h>
#include "cost_common.hpp"

namespace {
using namespace d6;
using cost::require;
constexpr int n=cost::joints;

enum class Kind { Bullet, Builtin, External };
struct Route {
    Kind kind;
    Backend backend;
    bool warm;
};

void check(D6Status s) {
    if (s!=D6_OK) throw std::runtime_error(statusMessage(s));
}

struct Host {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape sphere{.125f};
    std::unique_ptr<btRigidBody> storage[n+1];
    btRigidBody* bodies[n+1];
    btJointFeedback feedback[n]{};
    std::unique_ptr<btTypedConstraint> native[n];
    World w{&dispatcher,&broad,&config};
    Joint external[n];
    const Route route;
    const bool tgs;
    int steps=0;

    Host(int k,Route policy,const Session& session)
        :route(policy),tgs(route.backend==Backend::TGS) {
        cost::init(w);
        auto& si=w.getSolverInfo();
        if (route.warm) {
            check(w.enablePgsCache());
            si.m_solverMode|=SOLVER_USE_WARMSTARTING;
            si.m_warmstartingFactor=1;
        }
        si.m_numIterations=k;
        if (tgs) w.setTgsIterations(k,1);
        require(w.getTgsStatus().isOk(),"invalid TGS budget");
        for (int i=0;i<=n;++i) {
            storage[i].reset(new btRigidBody(i?1:0,nullptr,&sphere,
                                             i?btVector3(1,1,1):btVector3(0,0,0)));
            bodies[i]=storage[i].get();
            cost::add(w,bodies[i],i);
        }
        Parameters p;
        if (route.kind==Kind::External) {
            check(Parameters::defaults(session,p));
            check(p.setMotion(Axis::X,Motion::Locked));
        }
        const auto I=btTransform::getIdentity();
        for (int i=0;i<n;++i) {
            auto& a=*bodies[i];
            auto& b=*bodies[i+1];
            switch (route.kind) {
            case Kind::External:
                check(external[i].create(session,w,i+1,&a,&b,p,route.backend));
                break;
            case Kind::Builtin: {
                auto* joint=new btPhysXD6Constraint(a,b,I,I);
                native[i].reset(joint);
                btPhysXD6Parameters settings;
                for (int axis=0;axis<6;++axis)
                    settings.m_motion[axis]=axis?BT_CONSTRAINT_FREE:BT_CONSTRAINT_LOCKED;
                require(joint->setParameters(settings).isOk(),"builtin D6 settings");
                if (tgs) check(addPhysXTGS(w,*joint,true));
                else {
                    // addBulletPGS intentionally accepts only Bullet native types.
                    // The migrated D6 itself also implements the host SI interface.
                    w.addConstraint(joint,true);
                    require(w.setConstraintBackend(joint,BT_CONSTRAINT_BACKEND_BULLET).isOk(),
                            "builtin SI route rejected");
                }
                break;
            }
            case Kind::Bullet: {
                // Spring2 emits one bilateral lock even at exactly zero gap.
                auto* joint=new btGeneric6DofSpring2Constraint(a,b,I,I);
                native[i].reset(joint);
                joint->setLimit(0,0,0);
                for (int axis=1;axis<6;++axis) joint->setLimit(axis,1,-1);
                joint->enableFeedback(true);
                joint->setJointFeedback(&feedback[i]);
                check(addBulletPGS(w,*joint,true));
                break;
            }
            }
        }
    }
    ~Host() {
        for (int i=n-1;i>=0;--i) {
            if (native[i]) w.removeConstraint(native[i].get());
            else external[i].destroy();
        }
        for (int i=n;i>=0;--i) w.removeRigidBody(bodies[i]);
    }
    void step() {
        steps+=w.stepSimulation(cost::dt,1,cost::dt);
    }
    void validate(int count) {
        require(steps==count && w.lastStatus()==D6_OK && w.getTgsStatus().isOk(),"host step");
        require(w.getNumConstraints()==n && !dispatcher.getNumManifolds(),"host topology");
        require(w.getTgsPreparedRowCount()==(tgs?n:0) && !w.getInterleavedIterationCount() &&
                !w.getBulletPreparedContactRowCount(),"wrong solver rows");
        for (int i=0;i<n;++i) {
            auto* c=w.getConstraint(i);
            require(c && c->isEnabled() &&
                    w.getConstraintBackend(c)==(tgs?BT_CONSTRAINT_BACKEND_PHYSX_TGS:
                                                    BT_CONSTRAINT_BACKEND_BULLET),"route mismatch");
            if (route.kind==Kind::External) {
                JointInfo info;
                check(external[i].info(info));
                require(info.lastStatus==D6_OK && info.feedbackValid && !info.broken &&
                        info.backend==route.backend && info.completed==unsigned(count) &&
                        info.prepareCalls==unsigned(count),"external step accounting");
                D6InputV1 input;
                D6BatchV1 rows;
                check(external[i].lastPrepared(input,rows));
                require(rows.count==1 && rows.rows[0].kind==D6_ROW_LINEAR_LOCK &&
                        rows.rows[0].axis==0,"external lock identity");
                if (route.warm) {
                    CacheInfo cache;
                    check(external[i].cacheInfo(cache));
                    require(cache.admission==D6_REUSE_READY && cache.captured==1 &&
                            cache.seeded==1,"warm run did not seed");
                }
            } else {
                require(c==native[i].get(),"owner mismatch");
                if (route.kind==Kind::Builtin)
                    require(static_cast<btPhysXD6Constraint*>(c)->getStatus().isOk(),"builtin D6");
                btTypedConstraint::btConstraintInfo1 info{};
                c->getInfo1(&info);
                require(info.m_numConstraintRows==1,"native X-lock row count");
            }
        }
    }
};
}

int main(int argc,char** argv) try {
    const bool bench=argc==3 && std::strcmp(argv[2],"--bench")==0;
    if (argc!=2 && !bench) return 2;
    d6::Module module;
    d6::Session basic,advanced;
    check(module.open(argv[1]));
    check(module.acquire(basic));
    check(module.acquireAdvanced(advanced));
    if (bench) cost::header();
    const Route routes[]={
        {Kind::Bullet,Backend::PGS,false},
        {Kind::Builtin,Backend::PGS,false},{Kind::Builtin,Backend::TGS,false},
        {Kind::External,Backend::PGS,false},{Kind::External,Backend::TGS,false},
        {Kind::External,Backend::PGS,true}
    };
    for (auto route:routes) {
        const char* name=route.kind==Kind::Bullet?"bullet":route.kind==Kind::Builtin?"builtin":"external";
        const char* backend=route.backend==Backend::PGS?"pgs":"tgs";
        const char* mode=route.warm?"warm":"plain";
        try {
            cost::sweep(name,mode,backend,bench,[&](int k) {
                return std::unique_ptr<Host>(new Host(k,route,route.warm?advanced:basic));
            });
        } catch (...) {
            std::fprintf(stderr,"%s/%s/%s: ",name,mode,backend);
            throw;
        }
    }
    basic.reset(); advanced.reset();
    check(module.close());
    if (!bench) std::puts("EQUAL PASS routes=6 budgets=6 frames=40");
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"%s\n",e.what());
    return 1;
}
