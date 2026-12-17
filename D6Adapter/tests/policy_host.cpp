#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace {
using namespace d6;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#x); } } while (0)
const btScalar dt=btScalar(1)/128;
const btVector3 zero(0,0,0),load(.25f,-.375f,0);
const D6MassScale scales={.75f,1.5f,1.25f,.5f};
unsigned steps=0,sorted=0,hard=0,diagonalized=0,switches=0,rejected=0;
btVector3 vec(D6Vec3 v) { return btVector3(v.x,v.y,v.z); }
bool near(btScalar a,btScalar b) {
    return btFabs(a-b)<=btScalar(5e-6)*(1+btFabs(b));
}
bool near(const btVector3& a,const btVector3& b) {
    return (a-b).length()<=btScalar(1e-5)*(1+b.length());
}

// Inspect the host's latched public rows in addition to Joint::lastRows.
struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape shape{.1f};
    btRigidBody a{1,nullptr,&shape,btVector3(1,3,7)};
    btRigidBody b{2,nullptr,&shape,btVector3(2,4,6)};
    World world{&dispatcher,&broad,&config};
    btPhysXTgsJointRows observed;
    unsigned ticks=0;
    static void tick(btDynamicsWorld* w,btScalar) {
        auto& s=*static_cast<Scene*>(w->getWorldUserInfo());
        if (w->getConstraint(0)->getPhysXTgsJointRows(s.observed)) ++s.ticks;
    }
    Scene() {
        world.setGravity(zero);
        world.setTgsNativeFloatArithmetic(false);
        world.setTgsIterations(8,2);
        world.getSolverInfo().m_numIterations=24;
        for (auto* body:{&a,&b}) {
            body->setFlags(0);
            body->setActivationState(DISABLE_DEACTIVATION);
            world.addRigidBody(body,1,0);
        }
        world.setInternalTickCallback(tick,this,true);
    }
    ~Scene() {
        world.setInternalTickCallback(nullptr,nullptr,true);
        world.removeRigidBody(&b);
        world.removeRigidBody(&a);
    }
    void reset(bool angular) {
        for (auto* body:{&a,&b}) {
            body->setCenterOfMassTransform(btTransform::getIdentity());
            body->setAngularVelocity(zero);
            body->setLinearVelocity(zero);
        }
        if (!angular) b.setLinearVelocity(load);
    }
};

Parameters parameters(const Session& session,unsigned mode,bool angular) {
    Parameters p;
    CHECK(Parameters::defaults(session,p)==D6_OK);
    p.desc.preprocessing=mode;
    p.useForceLimits(true);
    CHECK(p.setMassScale(scales)==D6_OK);
    if (angular) {
        // Rotated target in an anisotropic metric, with both error and velocity.
        D6Pose goal=identityPose();
        goal.q={.2f,.4f,.4f,.8f};
        CHECK(p.setAngularMode(D6_SLERP)==D6_OK);
        CHECK(p.setDrive(Drive::Slerp,{48,4,128,0,1})==D6_OK);
        CHECK(p.setTarget(goal,{0,0,0},{.5f,-.25f,.75f})==D6_OK);
    } else {
        // The shader emits the Z pair before X/Y. Offset arms give the two
        // locked directions a nonzero mass product without any angular locks.
        D6Pose anchor=identityPose();
        anchor.p={.5f,.375f,.25f};
        for (unsigned i=0;i<2;++i) CHECK(p.setFrame(i,FrameSpace::Com,anchor)==D6_OK);
        CHECK(p.setMotion(Axis::X,Motion::Locked)==D6_OK);
        CHECK(p.setMotion(Axis::Y,Motion::Locked)==D6_OK);
        CHECK(p.setMotion(Axis::Z,Motion::Limited)==D6_OK);
        CHECK(p.setLinearLimit(Axis::Z,-.25f,.5f,D6Limit{})==D6_OK);
    }
    return p;
}

void attach(const Session& session,Scene& s,Joint& j,const Parameters& p,bool typed) {
    CHECK((typed?j.createReferenced(session,s.world,73,&s.a,&s.b,p,Backend::PGS):
                 j.create(session,s.world,73,&s.a,&s.b,p,Backend::PGS))==D6_OK);
    CHECK(bool(j.coordinate())==typed && s.world.getNumConstraints()==1);
}

void compareHost(const btPhysXTgsJointRows& host,const D6BatchV1& active,btTypedConstraint* owner) {
    CHECK(host.m_owner==owner && host.m_rows.size()==int(active.count));
    CHECK(host.m_linearMassScaleA==scales.linear0 && host.m_angularMassScaleA==scales.angular0 &&
          host.m_linearMassScaleB==scales.linear1 && host.m_angularMassScaleB==scales.angular1);
    for (unsigned i=0;i<active.count;++i) {
        const auto& r=active.rows[i];
        const auto& h=host.m_rows[int(i)];
        CHECK(h.m_linearA==vec(r.linear0) && h.m_linearB==-vec(r.linear1));
        CHECK(h.m_angularA==vec(r.angular0) && h.m_angularB==-vec(r.angular1));
        CHECK(h.m_geometricError==r.geometric_error && h.m_velocityTarget==r.velocity_target);
        CHECK(h.m_minImpulse==r.min_impulse && h.m_maxImpulse==r.max_impulse);
        CHECK(h.m_solveHint==int(r.solve_hint) && h.m_equality==(r.solve_hint==BT_TGS_HINT_EQUALITY));
        CHECK(h.m_angular==bool(r.flags&D6_ANGULAR) && h.m_outputForce && !h.m_improvedSlerp);
        CHECK(h.m_drive==bool(r.flags&D6_DRIVE_LIMIT) && h.m_driveLimitIsForce==h.m_drive);
        CHECK(h.m_spring==bool(r.flags&D6_SPRING) && h.m_keepBias==bool(r.flags&D6_KEEP_BIAS));
        if (h.m_spring) CHECK(h.m_stiffness==r.mod0 && h.m_damping==r.mod1);
    }
}

// The two test bodies start at identity, so principal and world axes agree.
btScalar product(const Scene& s,const D6RowV1& x,const D6RowV1& y,const D6MassScale& m) {
    return vec(x.linear0).dot(vec(y.linear0))*s.a.getInvMass()*m.linear0+
           vec(x.linear1).dot(vec(y.linear1))*s.b.getInvMass()*m.linear1+
           vec(x.angular0).dot(s.a.getInvInertiaDiagLocal()*vec(y.angular0))*m.angular0+
           vec(x.angular1).dot(s.b.getInvInertiaDiagLocal()*vec(y.angular1))*m.angular1;
}

void checkPlan(const Scene& s,const D6PolicyPlanV1& p,unsigned mode,bool angular) {
    const auto& raw=p.source;
    const auto& active=p.active;
    CHECK(p.version==D6PREP_ABI_V1 && p.size==sizeof(p) && p.mode==mode && p.limits_are_forces);
    CHECK(!p.omitted && raw.count==(angular?3u:4u) && active.count==raw.count);
    CHECK(p.metric.inverse_mass[0]==s.a.getInvMass() && p.metric.inverse_mass[1]==s.b.getInvMass());
    unsigned order[]={0,1,2,3};
    if (mode!=D6_PRE_LEGACY) std::stable_sort(order,order+raw.count,[&](unsigned x,unsigned y) {
        return raw.rows[x].solve_hint<raw.rows[y].solve_hint;
    });
    bool moved=false,mixed=false;
    for (unsigned i=0;i<active.count;++i) {
        const unsigned k=order[i];
        const auto& r=active.rows[i];
        const auto& origin=raw.rows[k];
        CHECK(p.origin[i]==int(k) && p.index[i]==i && r.axis==origin.axis && r.kind==origin.kind);
        CHECK(r.flags==origin.flags && r.solve_hint==origin.solve_hint &&
              r.min_impulse==origin.min_impulse && r.max_impulse==origin.max_impulse);
        CHECK(angular?(r.kind==D6_ROW_SLERP):!(r.flags&D6_ANGULAR));
        moved|=k!=i;
        btVector3 la=zero,lb=zero,aa=zero,ab=zero;
        btScalar error=0,target=0;
        unsigned contributors=0;
        for (unsigned j=0;j<raw.count;++j) {
            const auto& q=raw.rows[j];
            const btScalar w=p.weights[i][j];
            if (btFabs(w)>btScalar(1e-4)) ++contributors;
            if (mode<=D6_PRE_SORT) CHECK(w==(k==j?1:0));
            la+=vec(q.linear0)*w; lb+=vec(q.linear1)*w;
            aa+=vec(q.angular0)*w; ab+=vec(q.angular1)*w;
            error+=w*q.geometric_error;
            target+=w*q.velocity_target;
        }
        mixed|=contributors>1;
        CHECK(near(la,vec(r.linear0)) && near(lb,vec(r.linear1)));
        CHECK(near(aa,vec(r.angular0)) && near(ab,vec(r.angular1)));
        CHECK(near(error,r.geometric_error) && near(target,r.velocity_target));
        CHECK(p.classification[i]==D6_RESPONSE_REGULAR && p.response[i]>0);
        CHECK(near(p.response[i],product(s,r,r,scales)));
        CHECK(near(p.unscaled[i],product(s,r,r,{1,1,1,1})));
    }
    CHECK(moved==(!angular && mode!=D6_PRE_LEGACY));
    CHECK(mixed==(angular?mode==D6_PRE_IMPROVED_SLERP:mode>=D6_PRE_ORTHOGONAL));
    if (!angular && mode==D6_PRE_SORT) ++sorted;
    if (!angular && mixed) {
        CHECK(near(product(s,active.rows[0],active.rows[1],scales),0));
        if (mode==D6_PRE_ORTHOGONAL) ++hard;
    }
    if (angular && mixed) ++diagonalized;
}

void exercise(const Session& session,bool typed,unsigned mode,bool angular) {
    Scene s;
    Joint j;
    attach(session,s,j,parameters(session,mode,angular),typed);
    for (auto backend:{Backend::PGS,Backend::TGS}) {
        s.reset(angular);
        if (backend==Backend::TGS) { CHECK(j.setBackend(backend)==D6_OK); ++switches; }
        auto* host=s.world.getConstraint(0);
        CHECK(host->getPhysXTgsSettings().m_disablePreprocessing);
        CHECK(s.world.getConstraintBackend(host)==(backend==Backend::PGS?
              BT_CONSTRAINT_BACKEND_BULLET:BT_CONSTRAINT_BACKEND_PHYSX_TGS));
        D6PolicyPlanV1 plan;
        CHECK(j.lastPlan(plan)==D6_NO_SAMPLE);
        const auto before=s.ticks;
        JointInfo info;
        CHECK(s.world.stepSimulation(0,0)==0 && s.ticks==before);
        CHECK(j.info(info)==D6_OK && info.prepareCalls==before && !info.hasLastBatch);
        CHECK(s.world.stepSimulation(dt,1,dt)==1 && s.world.lastStatus()==D6_OK);
        CHECK(s.world.getTgsStatus().isOk() && s.ticks==before+1 && !s.dispatcher.getNumManifolds());
        CHECK(j.lastPlan(plan)==D6_OK);
        D6InputV1 input;
        D6BatchV1 raw,replay;
        CHECK(j.lastPrepared(input,raw)==D6_OK && input.desc.preprocessing==mode);
        CHECK(session.prepare(input,replay)==D6_OK);
        CHECK(!std::memcmp(&raw,&replay,sizeof(raw)) && !std::memcmp(&raw,&plan.source,sizeof(raw)));
        checkPlan(s,plan,mode,angular);
        btPhysXTgsJointRows copy;
        CHECK(j.lastRows(copy)==D6_OK);
        compareHost(copy,plan.active,host);
        compareHost(s.observed,plan.active,host);
        CHECK(s.world.getTgsPreparedRowCount()==(backend==Backend::TGS?int(plan.active.count):0));
        CHECK(j.info(info)==D6_OK && info.lastStatus==D6_OK && info.feedbackValid);
        CHECK(info.backend==backend && (info.hostFlags&BT_PX_DISABLE_PREPROCESSING));
        CHECK(info.completed==s.ticks && info.prepareCalls==s.ticks && info.hasLastBatch);
        if (angular) {
            CHECK(info.torqueA.length()>btScalar(.01) && near(info.torqueA,-info.torqueB));
            CHECK(near(s.a.getAngularVelocity(),s.a.getInvInertiaDiagLocal()*info.torqueA*(dt*scales.angular0)));
            CHECK(near(s.b.getAngularVelocity(),s.b.getInvInertiaDiagLocal()*info.torqueB*(dt*scales.angular1)));
        } else {
            CHECK(info.forceA.length()>btScalar(.01) && near(info.forceA,-info.forceB));
            CHECK(near(s.a.getLinearVelocity(),info.forceA*(dt*scales.linear0*s.a.getInvMass())));
            CHECK(near(s.b.getLinearVelocity()-load,info.forceB*(dt*scales.linear1*s.b.getInvMass())));
        }
        ++steps;
    }
}

void crossKindGuard(const Session& session,bool typed) {
    Scene s;
    Joint j;
    auto p=parameters(session,D6_PRE_ORTHOGONAL,false);
    for (auto axis:{Axis::Twist,Axis::Swing1,Axis::Swing2})
        CHECK(p.setMotion(axis,Motion::Locked)==D6_OK);
    attach(session,s,j,p,typed);
    CHECK(j.setBackend(Backend::TGS)==D6_UNSUPPORTED);
    JointInfo info;
    CHECK(j.info(info)==D6_OK && info.backend==Backend::PGS && !info.prepareCalls);
    ++rejected;
}
}

int main(int argc,char** argv) try {
    if (argc!=2) return 2;
    d6::Module module;
    d6::Session session;
    CHECK(module.open(argv[1])==D6_OK && module.acquireAdvanced(session)==D6_OK);
    for (bool typed:{false,true}) {
        for (unsigned mode=0;mode<=D6_PRE_IMPROVED_SLERP;++mode)
            for (bool angular:{false,true}) exercise(session,typed,mode,angular);
        crossKindGuard(session,typed);
    }
    session.reset();
    CHECK(module.close()==D6_OK);
    CHECK(steps==32 && sorted==4 && hard==4 && diagonalized==4 && switches==16 && rejected==2);
    std::printf("POLICY PASS registrations=2 backends=2 modes=4 steps=%u sort=%u hard=%u "
                "slerp=%u switches=%u cross_kind_rejected=%u\n",
                steps,sorted,hard,diagonalized,switches,rejected);
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"POLICY FAIL step=%u %s\n",steps,e.what());
    return 1;
}
