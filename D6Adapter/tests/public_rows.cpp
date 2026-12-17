// Read the host's actual public rows while both objects are latched for a
// substep. The two pairs share a world but have no bodies or contacts in common.
#include <d6adapter/joint.hpp>
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXD6Constraint.h>
#include "edges.hpp"
#include <cstdio>
#include <cstring>

namespace {
using namespace d6;
#define CHECK(e) do { if (!(e)) { std::fprintf(stderr,"%s:%d: %s\n",__func__,__LINE__,#e); return false; } } while (0)
const btScalar dt=btScalar(1)/128;

btVector3 vec(D6Vec3 p) { return btVector3(p.x,p.y,p.z); }
btQuaternion rot(D6Quat q) { return btQuaternion(q.x,q.y,q.z,q.w); }
bool near(const btVector3& a,const btVector3& b) {
    return (a-b).length()<=btScalar(2e-5)*(1+b.length());
}

bool row(const btPhysXTgs1DRow& x,const D6RowV1& r,bool forces) {
    // The B Jacobian already carries the sign used by Jv. Impulse conversion
    // belongs to backend preparation and must not change these bounds.
    CHECK(x.m_linearA==vec(r.linear0) && x.m_angularA==vec(r.angular0));
    CHECK(x.m_linearB==-vec(r.linear1) && x.m_angularB==-vec(r.angular1));
    CHECK(x.m_geometricError==r.geometric_error && x.m_velocityTarget==r.velocity_target);
    CHECK(x.m_minImpulse==r.min_impulse && x.m_maxImpulse==r.max_impulse);
    CHECK(x.m_solveHint==int(r.solve_hint) && x.m_equality==(r.solve_hint==BT_TGS_HINT_EQUALITY));
    CHECK(x.m_drive==bool(r.flags&D6_DRIVE_LIMIT) && x.m_driveLimitIsForce==(x.m_drive && forces));
    CHECK(x.m_outputForce==bool(r.flags&D6_OUTPUT_FORCE) && x.m_angular==bool(r.flags&D6_ANGULAR));
    CHECK(x.m_spring==bool(r.flags&D6_SPRING) && x.m_accelerationSpring==bool(r.flags&D6_ACCELERATION));
    CHECK(x.m_keepBias==(!x.m_spring && bool(r.flags&D6_KEEP_BIAS)));
    CHECK(x.m_restitutionEnabled==bool(r.flags&D6_RESTITUTION));
    CHECK(x.m_stiffness==(x.m_spring?r.mod0:0) && x.m_damping==(x.m_spring?r.mod1:0));
    CHECK(x.m_restitution==(x.m_restitutionEnabled?r.mod0:0));
    CHECK(x.m_bounceThreshold==(x.m_restitutionEnabled?r.mod1:0));
    CHECK(!x.m_improvedSlerp && !x.m_hasAnchors);
    return true;
}

struct Probe {
    btTypedConstraint* host[2]={nullptr,nullptr};
    D6BatchV1 expected={};
    btVector3 anchorA=btVector3(0,0,0);
    bool forces=false,passed=false;
    unsigned calls=0;

    bool read() const {
        const auto& m=expected.mass_scale;
        for (auto* c:host) for (unsigned pass=0;pass<2;++pass) {
            btPhysXTgsJointRows rows;
            CHECK(c->getPhysXTgsJointRows(rows) && rows.m_owner==c);
            CHECK(rows.m_rows.size()==int(expected.count));
            CHECK(rows.m_linearMassScaleA==m.linear0 && rows.m_angularMassScaleA==m.angular0);
            CHECK(rows.m_linearMassScaleB==m.linear1 && rows.m_angularMassScaleB==m.angular1);
            CHECK(near(rows.m_anchorA,anchorA) && near(rows.m_anchorB,vec(expected.anchor[1])));
            CHECK(near(rows.m_body0WorldOffset,vec(expected.body0_world_offset)));
            for (unsigned i=0;i<expected.count;++i) {
                if (!row(rows.m_rows[int(i)],expected.rows[i],forces)) {
                    std::fprintf(stderr,"type=%d ordinal=%u kind=%u\n",int(c->getConstraintType()),i,expected.rows[i].kind);
                    return false;
                }
            }
        }
        return true;
    }
    static void tick(btDynamicsWorld* world,btScalar) {
        auto& probe=*static_cast<Probe*>(world->getWorldUserInfo());
        ++probe.calls;
        probe.passed=probe.read();
    }
};

struct Coverage {
    unsigned cases=0,kinds=0,flags=0,rows=0,zero=0,full=0;
};

bool exercise(const Session& session,const D6InputV1& input,Backend backend,Coverage& coverage) {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher(&cfg);
    btDbvtBroadphase broadphase;
    btSphereShape shape(btScalar(.1));
    const btVector3 inertia(1,2,3);
    btRigidBody a(1,nullptr,&shape,inertia),b(2,nullptr,&shape,inertia);
    btRigidBody c(1,nullptr,&shape,inertia),d(2,nullptr,&shape,inertia);
    Probe probe;
    World world(&dispatcher,&broadphase,&cfg);
    world.setGravity(btVector3(0,0,0));
    world.setTgsIterations(8,2);
    for (auto* body:{&a,&b,&c,&d}) {
        const auto& t=input.body[body==&b || body==&d];
        body->setCenterOfMassPose(vec(t.p),rot(t.q));
        body->setActivationState(DISABLE_DEACTIVATION);
        world.addRigidBody(body,1,0);
    }
    Parameters p;
    CHECK(Parameters::defaults(session,p)==D6_OK);
    p.desc=input.desc;
    Joint primary,referenced;
    CHECK(primary.create(session,world,71,&a,&b,p,backend)==D6_OK);
    CHECK(referenced.createReferenced(session,world,72,&c,&d,p,backend)==D6_OK);
    probe.host[0]=world.getConstraintLifecycle().find(71);
    probe.host[1]=referenced.coordinate();
    CHECK(probe.host[0] && probe.host[1] && probe.host[0]!=probe.host[1]);
    CHECK(world.getNumConstraints()==2);
    for (auto* host:probe.host)
        CHECK(world.getConstraintBackend(host)==(backend==Backend::TGS?BT_CONSTRAINT_BACKEND_PHYSX_TGS:BT_CONSTRAINT_BACKEND_BULLET));
    auto& expected=probe.expected;
    CHECK(session.prepare(input,expected)==D6_OK);
    probe.forces=p.desc.limits_are_forces!=0;
    // In the only fixture with a linear lock, local X is exactly world Y.
    probe.anchorA=vec(expected.anchor[1]);
    if (expected.locked&7u) {
        CHECK((expected.locked&7u)==1u);
        probe.anchorA.setY(expected.anchor[0].y);
    }
    world.setInternalTickCallback(Probe::tick,&probe,true);
    CHECK(world.stepSimulation(0,0)==0 && probe.calls==0);
    const int steps=world.stepSimulation(dt,0);
    world.setInternalTickCallback(nullptr,nullptr,true);
    CHECK(steps==1 && world.getTgsStatus().isOk() && probe.passed && probe.calls==1);
    for (auto* joint:{&primary,&referenced}) {
        JointInfo info;
        CHECK(joint->info(info)==D6_OK && info.lastStatus==D6_OK && info.prepareCalls==1);
        CHECK(info.backend==backend && info.hasLastBatch && !info.broken);
        D6InputV1 captured;
        D6BatchV1 raw;
        CHECK(joint->lastPrepared(captured,raw)==D6_OK);
        CHECK(!std::memcmp(&raw,&expected,sizeof(raw)));
        const auto& feedback=probe.host[joint==&referenced]->getPhysXTgsFeedback();
        CHECK(near(info.force,feedback.m_linearImpulse/dt));
        CHECK(info.feedbackValid && info.hostAngularImpulse==feedback.m_angularImpulse &&
              info.hostLinearImpulse==feedback.m_linearImpulse);
        CHECK(near(info.torque,feedback.m_torqueA-vec(raw.body0_world_offset).cross(feedback.m_forceA)));
        if (backend==Backend::PGS) CHECK(near(info.torque,feedback.m_angularImpulse/dt));
        btPhysXTgsJointRows copy;
        CHECK(joint->lastRows(copy)==D6_OK && copy.m_owner==probe.host[joint==&referenced]);
        CHECK(copy.m_rows.size()==int(raw.count) && near(copy.m_anchorA,probe.anchorA));
        for (int i=0;i<copy.m_rows.size();++i) CHECK(row(copy.m_rows[i],raw.rows[i],probe.forces));
        CHECK(joint->info(info)==D6_OK && info.prepareCalls==1);
    }
    CHECK(near(a.getLinearVelocity(),c.getLinearVelocity()) && near(b.getLinearVelocity(),d.getLinearVelocity()));
    CHECK(near(a.getAngularVelocity(),c.getAngularVelocity()) && near(b.getAngularVelocity(),d.getAngularVelocity()));
    CHECK(referenced.destroy()==D6_OK && primary.destroy()==D6_OK && !world.getNumConstraints());
    ++coverage.cases;
    coverage.rows+=expected.count;
    coverage.zero+=expected.count==0;
    coverage.full+=expected.count==D6PREP_MAX_ROWS;
    for (unsigned i=0;i<expected.count;++i) {
        coverage.kinds|=1u<<expected.rows[i].kind;
        coverage.flags|=expected.rows[i].flags;
    }
    return true;
}

bool suite(const Session& session,Backend backend) {
    D6InputV1 defaults;
    CHECK(session.defaults(defaults)==D6_OK);
    Coverage coverage;
    bool passed=true;
    const auto run=[&](const std::string& name,D6InputV1 x) {
        x.desc.mass_scale={.5f,1.25f,.75f,1.5f};
        if (!exercise(session,x,backend,coverage)) {
            std::fprintf(stderr,"case=%s backend=%s\n",name.c_str(),backend==Backend::PGS?"PGS":"TGS");
            passed=false;
        }
    };
    edgeCases(defaults,[&](const std::string& name,const D6InputV1& v,bool accept) {
        if (accept && (name=="free_zero_rows" || name=="capacity_20_force" || name=="capacity_20_impulse" ||
                       name=="drive_1_locks_0_target" || name=="interval_3_0"))
            run(name,v);
    });
    D6InputV1 lock=defaults;
    lock.desc.axis[0].motion=D6_LOCKED;
    lock.desc.angular_locked=7;
    lock.body[0].q=lock.body[1].q={.5f,.5f,.5f,.5f};
    lock.body[1].p={.375f,.125f,-.25f};
    run("rotated_partial_lock",lock);
    CHECK(passed && coverage.cases==6 && coverage.zero==1 && coverage.full==2);
    CHECK(coverage.kinds==0x1fff && coverage.flags==0x7f);
    std::printf("public_rows backend=%s pairs=%u rows_per_route=%u kinds=0x%x flags=0x%x\n",
                backend==Backend::PGS?"PGS":"TGS",coverage.cases,coverage.rows,coverage.kinds,coverage.flags);
    return true;
}
}
int main(int argc,char** argv) {
    Module module;
    Session session;
    if (argc!=2 || module.open(argv[1])!=D6_OK || module.acquire(session)!=D6_OK) return 1;
    const bool pgs=suite(session,Backend::PGS),tgs=suite(session,Backend::TGS);
    session.reset();
    return module.close()==D6_OK && pgs && tgs ? 0 : 1;
}
