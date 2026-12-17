// The reference links the original standalone archive. The implementation
// under test is reached only through the provider's public C tables.
#include <d6adapter/advanced.h>
#include "PhysXZeroRows.h"
#include "PhysXRowResponse.h"
#include <dlfcn.h>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace {
namespace px=physxbridge;
using physx::PxVec3;
using physx::PxMat33;
enum Fixture { LocksAndLimits, Slerp, Dependent, ExactZero, ThreeTerms, Inconsistent, Empty };
unsigned cases=0,rows=0,weights=0,omitted=0,sorted=0,hard=0,diagonalized=0,retained=0;
#define CHECK(e) do { if (!(e)) { std::fprintf(stderr,"case=%u %s:%d ",cases,__func__,__LINE__); throw std::runtime_error(#e); } } while (0)

PxVec3 vec(D6Vec3 v) { return PxVec3(v.x,v.y,v.z); }
PxMat33 matrix(const D6Vec3* m) { return PxMat33(vec(m[0]),vec(m[1]),vec(m[2])); }
void equal(float a,float b) { CHECK(std::memcmp(&a,&b,sizeof(a))==0); }
void equal(const PxVec3& a,D6Vec3 b) { equal(a.x,b.x); equal(a.y,b.y); equal(a.z,b.z); }

// These two roots give diagonal inertia on body A and a rotated principal
// frame on B. Off-diagonal response makes SLERP diagonalization observable.
D6MetricV1 metric() {
    D6MetricV1 m={};
    m.inverse_mass[0]=m.inverse_mass[1]=1;
    m.local[0]={1,4,9}; m.local[1]={36,1,4};
    m.root[0][0]={1,0,0}; m.root[0][1]={0,2,0}; m.root[0][2]={0,0,3};
    m.root[1][0]={5,2,0}; m.root[1][1]={2,2,0}; m.root[1][2]={0,0,2};
    for (unsigned side=0;side<2;++side) {
        const auto root=matrix(m.root[side]);
        const auto inverse=root*root;
        for (unsigned k=0;k<3;++k) {
            const auto& v=inverse[k];
            m.inertia[side][k]={v.x,v.y,v.z};
        }
    }
    return m;
}

D6BatchV1 fixture(const D6PrepApiV1& prep,Fixture kind,D6MassScale scale) {
    D6InputV1 x;
    CHECK(prep.defaults(&x,sizeof(x))==D6_OK);
    auto& d=x.desc;
    d.mass_scale=scale;
    if (kind==LocksAndLimits) {
        d.axis[0].motion=d.axis[1].motion=D6_LOCKED;
        d.axis[2].motion=D6_LIMITED;
        d.axis[2].limit.restitution=.25f;
        d.angular_locked=7;
        d.frame[1].p={1,.5f,.125f};
    } else if (kind==Slerp) {
        d.angular_config=D6_SLERP;
        d.slerp={0,8,32,1,1};
        d.angular_velocity={1,-2,3};
        d.axis[0].drive={16,4,8,0,1};
        d.axis[0].target_position=.25f;
    } else if (kind!=Empty) {
        for (auto& a:d.axis) a.motion=D6_LOCKED;
    }
    D6BatchV1 raw;
    CHECK(prep.prepare(&x,sizeof(x),&raw,sizeof(raw),D6PREP_MAX_ROWS)==D6_OK);
    CHECK(raw.count<=D6PREP_MAX_ROWS);
    if (kind==LocksAndLimits) CHECK(raw.count==7);
    else if (kind==Slerp) CHECK(raw.count==4);
    else if (kind==Empty) CHECK(raw.count==0);
    else {
        // Controlled certificate fixtures only. Real D6 locks need not
        // exhibit a physically redundant basis at an ordinary pose.
        CHECK(raw.count==3 && raw.rows[2].kind==D6_ROW_LINEAR_LOCK);
        auto& z=raw.rows[2];
        if (kind==Dependent) z.linear0=z.linear1={2,0,0};
        else if (kind==ThreeTerms) z.linear0=z.linear1={1,1,0};
        else {
            z.linear0=z.linear1={0,0,0};
            if (kind==Inconsistent) z.geometric_error=.125f;
        }
    }
    return raw;
}

px::D6DriveRows unpack(const D6BatchV1& raw) {
    px::D6DriveRows src={};
    src.count=int(raw.count);
    src.locked=raw.locked; src.limited=raw.limited; src.driving=raw.driving;
    for (int i=0;i<src.count;++i) {
        const auto& a=raw.rows[i];
        auto& b=src.rows[i];
        src.ids[i]={a.axis,px::D6DriveRowKind(a.kind)};
        b.linear0=vec(a.linear0); b.linear1=vec(a.linear1);
        b.angular0=vec(a.angular0); b.angular1=vec(a.angular1);
        b.geometricError=a.geometric_error; b.velocityTarget=a.velocity_target;
        b.minImpulse=a.min_impulse; b.maxImpulse=a.max_impulse;
        b.flags=physx::PxU16(a.flags); b.solveHint=physx::PxU16(a.solve_hint);
        if (a.flags&D6_SPRING) {
            b.mods.spring.stiffness=a.mod0; b.mods.spring.damping=a.mod1;
        } else {
            b.mods.bounce.restitution=a.mod0; b.mods.bounce.velocityThreshold=a.mod1;
        }
    }
    return src;
}

void compareRow(const px::D6DriveRows& ref,int i,const D6RowV1& v) {
    const auto& r=ref.rows[i];
    CHECK(v.kind==uint32_t(ref.ids[i].kind) && v.axis==ref.ids[i].axis);
    CHECK(v.flags==r.flags && v.solve_hint==r.solveHint);
    equal(r.linear0,v.linear0); equal(r.angular0,v.angular0);
    equal(r.linear1,v.linear1); equal(r.angular1,v.angular1);
    equal(r.geometricError,v.geometric_error); equal(r.velocityTarget,v.velocity_target);
    equal(r.minImpulse,v.min_impulse); equal(r.maxImpulse,v.max_impulse);
    float mods[2];
    std::memcpy(mods,&r.mods,sizeof(mods));
    equal(mods[0],v.mod0); equal(mods[1],v.mod1);
}

void compare(const D6PolicyApiV1& api,Fixture kind,const D6BatchV1& raw,
             const D6MetricV1& m,unsigned mode,bool compact,bool forces) {
    const auto src=unpack(raw);
    px::PreprocessMass mass;
    mass.invMass0=m.inverse_mass[0]; mass.invMass1=m.inverse_mass[1];
    mass.sqrtInvInertia0=matrix(m.root[0]); mass.sqrtInvInertia1=matrix(m.root[1]);
    const auto& s=raw.mass_scale;
    mass.scales.linear0=s.linear0; mass.scales.linear1=s.linear1;
    mass.scales.angular0=s.angular0; mass.scales.angular1=s.angular1;
    const px::PreprocessMode modes[]={px::PreprocessMode::Legacy,px::PreprocessMode::SortOnly,
        px::PreprocessMode::HardOrthogonalize,px::PreprocessMode::ImprovedSlerp};
    px::D6DriveRows full={},active={};
    px::D6RowTransform square={},reduced={};
    px::D6RowSelection selection;
    CHECK(px::preprocessD6Rows(src,mass,modes[mode],full,square));
    if (compact) CHECK(px::compactD6ZeroEqualities(src,full,square,active,reduced,selection));
    const auto& expected=compact?active:full;
    const auto& t=compact?reduced:square;
    D6PolicyPlanV1 p;
    CHECK(api.transform(&raw,&m,mode,compact,forces,&p)==D6_OK);
    CHECK(p.version==D6PREP_ABI_V1 && p.size==sizeof(p) && p.mode==mode && p.limits_are_forces==forces);
    CHECK(!std::memcmp(&p.metric,&m,sizeof(m)) && !std::memcmp(&p.source,&raw,sizeof(raw)));
    CHECK(p.active.count==unsigned(expected.count) && p.omitted==selection.omittedMask);
    CHECK(p.active.locked==expected.locked && p.active.limited==expected.limited && p.active.driving==expected.driving);
    CHECK(!std::memcmp(&p.active.mass_scale,&s,sizeof(s)));
    const bool orthogonal=mode==D6_PRE_ORTHOGONAL || mode==D6_PRE_IMPROVED_SLERP;
    const bool drop=compact && (kind==ExactZero || (orthogonal && kind==Dependent));
    CHECK(p.omitted==(drop?4u:0u));
    omitted+=unsigned(drop);
    // Exact zero geometry alone is insufficient for the three-term witness.
    if (compact && ((kind==ThreeTerms && orthogonal) || kind==Inconsistent)) {
        CHECK(p.active.count==3 && p.response[2]==0);
        CHECK(p.classification[2]==(kind==ThreeTerms?D6_RESPONSE_EXACT_ZERO:D6_RESPONSE_INCONSISTENT));
        ++retained;
    }
    bool mixed=false,permuted=false;
    for (int i=0;i<expected.count;++i) {
        const int original=compact?selection.originalIndex[i]:i;
        CHECK(p.index[i]==unsigned(original) && p.origin[i]==t.sourceIndex[i]);
        permuted|=original!=t.sourceIndex[i];
        compareRow(expected,i,p.active.rows[i]);
        for (int j=0;j<src.count;++j) {
            equal(t.weights[i][j],p.weights[i][j]);
            mixed|=j!=t.sourceIndex[i] && p.weights[i][j]!=0;
            ++weights;
        }
        const auto& r=expected.rows[i];
        const float a0=r.angular0.dot(matrix(m.inertia[0])*r.angular0);
        const float a1=r.angular1.dot(matrix(m.inertia[1])*r.angular1);
        const float l0=r.linear0.dot(r.linear0)*mass.invMass0;
        const float l1=r.linear1.dot(r.linear1)*mass.invMass1;
        equal(l0+l1+a0+a1,p.unscaled[i]);
        equal(l0*s.linear0+l1*s.linear1+a0*s.angular0+a1*s.angular1,p.response[i]);
        CHECK(uint32_t(px::inspectRowResponse(r,p.response[i],std::numeric_limits<float>::epsilon()))==p.classification[i]);
        ++rows;
    }
    if (kind==LocksAndLimits) {
        CHECK(permuted==(mode!=D6_PRE_LEGACY) && mixed==orthogonal);
        sorted+=unsigned(mode==D6_PRE_SORT && permuted);
        hard+=unsigned(mode==D6_PRE_ORTHOGONAL && mixed);
    }
    if (kind==Slerp) {
        CHECK(mixed==(mode==D6_PRE_IMPROVED_SLERP));
        diagonalized+=unsigned(mixed);
    }
    ++cases;
}
}

int main(int argc,char** argv) try {
    CHECK(argc==2);
    void* handle=dlopen(argv[1],RTLD_NOW|RTLD_LOCAL);
    CHECK(handle);
    auto shader=reinterpret_cast<D6QueryFn>(dlsym(handle,D6PREP_ENTRY));
    auto query=reinterpret_cast<D6PolicyQueryFn>(dlsym(handle,D6_POLICY_ENTRY));
    D6PrepApiV1 prep={};
    D6PolicyApiV1 api={};
    CHECK(shader && shader(D6PREP_ABI_V1,sizeof(prep),&prep)==D6_OK && prep.defaults && prep.prepare);
    CHECK(prep.input_bytes==sizeof(D6InputV1) && prep.batch_bytes==sizeof(D6BatchV1));
    CHECK(query && query(D6PREP_ABI_V1,sizeof(api),&api)==D6_OK && api.transform);
    CHECK(api.plan_bytes==sizeof(D6PolicyPlanV1) && api.metric_bytes==sizeof(D6MetricV1));
    const auto m=metric();
    const D6MassScale scales[]={{1,1,1,1},{.5f,.25f,1.5f,2},{0,0,1,.5f}};
    for (auto scale:scales) for (int k=LocksAndLimits;k<=Empty;++k) {
        const auto raw=fixture(prep,Fixture(k),scale);
        for (unsigned mode=0;mode<4;++mode)
            for (unsigned mask=0;mask<4;++mask)
                compare(api,Fixture(k),raw,m,mode,mask&1,mask&2);
    }
    CHECK(cases==336 && sorted && hard && diagonalized && omitted && retained);
    CHECK(dlclose(handle)==0);
    std::printf("ORACLE PASS cases=%u scales=3 modes=4 rows=%u weights=%u sort=%u hard=%u slerp=%u omitted=%u retained=%u\n",
                cases,rows,weights,sorted,hard,diagonalized,omitted,retained);
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); return 1; }
