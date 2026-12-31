// An isolated test executable. No copy or edits of the original implementation.
// Only this translation unit may access the counter fields to construct the last
// two legal states. Every operation under test is in the frozen archive.
#include "btPhysXTwoPhase.h"
#include "btPhysXD6DriveConstraint.h"
#include "btBulletDynamicsCommon.h"
#include "btBulletP2PPhaseConstraint.h"
#include <memory>
#include <stdexcept>
#include <limits>
#include <cstdio>
#define REQUIRE(x) do { if (!(x)) throw std::runtime_error(#x); } while (false)
template<class Error,class Fun> void mustReject(Fun f) {
    try { f(); } catch (const Error&) {return;}
    throw std::runtime_error("unexpected success");
}

int main() try {
    using namespace physxbridge;
    TwoPhaseContext c;
    btRigidBody a(1,nullptr,nullptr,btVector3(1,1,1)),b(1,nullptr,nullptr,btVector3(1,1,1));
    a.setCenterOfMassTransform(btTransform::getIdentity());
    b.setCenterOfMassTransform(btTransform::getIdentity());
    D6Drive params{};
    btPhysXD6DriveConstraint d(c,a,b,params);
    const auto last=std::numeric_limits<std::uint64_t>::max();
    REQUIRE(d.getParameterRevision()==1);
    d.m_parameterRevision=last-1;
    params.distance=2;
    d.setParameters(params);
    REQUIRE(d.getParameterRevision()==last && d.m_parameters.distance==2);
    auto epoch=d.m_cacheEpoch;
    params.distance=3;
    mustReject<std::overflow_error>([&]{ d.setParameters(params); });
    mustReject<std::overflow_error>([&]{ d.clearQuaternionState(); });
    REQUIRE(d.getParameterRevision()==last && d.m_parameters.distance==2 && d.m_cacheEpoch==epoch);
    d.setImpulseCacheEnabled(true);
    d.m_cacheEpoch=last-1;
    d.invalidateForceFeedback();
    REQUIRE(d.m_cacheEpoch==last && d.isImpulseCacheEnabled() && !d.m_cacheEpochExhausted);
    d.m_cache.valid=true; // marker only, no fabricated impulses enter a solver
    d.invalidateForceFeedback();
    REQUIRE(d.m_cacheEpoch==last && !d.isImpulseCacheEnabled() && d.m_cacheEpochExhausted && !d.m_cache.valid);
    d.invalidateForceFeedback();
    d.setImpulseCacheEnabled(false);
    mustReject<std::overflow_error>([&]{ d.setImpulseCacheEnabled(true); });
    REQUIRE(!d.isImpulseCacheEnabled() && d.m_cacheEpoch==last && !d.m_cache.valid);
    std::puts("A08 PASS revision=terminal revision_rejections=2 epoch=terminal stale=0 restart_rejected=1");

    std::unique_ptr<btBulletP2PPhaseConstraint> wrapped;
    const btVector3 initial(.25f,.125f,.5f);
    {
        btPoint2PointConstraint src(a,b,initial,initial);
        src.setParam(BT_CONSTRAINT_ERP,.375f);
        src.m_setting.m_damping=.75f;
        wrapped.reset(new btBulletP2PPhaseConstraint(c,src));
        src.setPivotA(btVector3(1,1,1));
        src.m_setting.m_damping=.5f;
        src.setParam(BT_CONSTRAINT_ERP,.125f);
        src.setParam(BT_CONSTRAINT_CFM,.0625f);
        mustReject<std::invalid_argument>([&]{btBulletP2PPhaseConstraint bad(c,src);});
    }
    const auto& p=wrapped->getParameters();
    REQUIRE(!p.useWorldErp && p.erp==.375f && p.pivotA==initial && p.damping==.75f);
    std::puts("A05 PASS source_mutated=1 source_destroyed=1 nonzero_cfm_rejected=1");

    btPhysXD6DriveConstraint direct(c,a,b,D6Drive{});
    btPoint2PointConstraint native(a,b,initial,initial);
    native.setParam(BT_CONSTRAINT_ERP,.25f);
    native.setParam(BT_CONSTRAINT_CFM,.0625f);
    const auto rev=direct.getParameterRevision();
    for(int code:{BT_CONSTRAINT_ERP,BT_CONSTRAINT_CFM,BT_CONSTRAINT_STOP_ERP,BT_CONSTRAINT_STOP_CFM}){
        mustReject<std::invalid_argument>([&]{direct.setParam(code,.5f);});
        mustReject<std::invalid_argument>([&]{(void)direct.getParam(code);});
    }
    REQUIRE(native.getParam(BT_CONSTRAINT_ERP)==.25f && native.getParam(BT_CONSTRAINT_CFM)==.0625f);
    REQUIRE(direct.getParameterRevision()==rev);
    std::puts("A16 PASS get_rejected=4 set_rejected=4 unchanged_native=1");
    return 0;
} catch(const std::exception& e) { std::fprintf(stderr,"ERROR %s\n",e.what()); return 1; }
