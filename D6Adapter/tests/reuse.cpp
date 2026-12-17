// ABI-only tests. Transform and reuse are supplied by the loaded provider.
#include <d6adapter/advanced.h>
#include <dlfcn.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <utility>

#define CHECK(e) do { if (!(e)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#e); } } while (0)

namespace {
D6PrepApiV1 prep;
D6PolicyApiV1 api;
unsigned rejected=0;

D6ReuseContextV1 context(uint32_t flags) {
    D6ReuseContextV1 c={};
    c.version=D6PREP_ABI_V1; c.size=sizeof(c);
    c.owner=(1ULL<<36)+601; c.epoch=3; c.revision=7; c.substep=11;
    c.dt=.125f; c.position_iterations=4; c.velocity_iterations=1; c.flags=flags;
    return c;
}

D6InputV1 defaults() {
    D6InputV1 x;
    CHECK(prep.defaults(&x,sizeof(x))==D6_OK);
    return x;
}
D6BatchV1 raw(const D6InputV1& x) {
    D6BatchV1 b;
    CHECK(prep.prepare(&x,sizeof(x),&b,sizeof(b),D6PREP_MAX_ROWS)==D6_OK);
    return b;
}
D6PolicyPlanV1 plan(const D6BatchV1& b,uint32_t mode=D6_PRE_ORTHOGONAL,bool omit=false) {
    D6MetricV1 metric={};
    metric.inverse_mass[1]=1;
    metric.local[1]={1,1,1};
    metric.root[1][0]=metric.inertia[1][0]={1,0,0};
    metric.root[1][1]=metric.inertia[1][1]={0,1,0};
    metric.root[1][2]=metric.inertia[1][2]={0,0,1};
    D6PolicyPlanV1 p;
    CHECK(api.transform(&b,&metric,mode,omit,1,&p)==D6_OK);
    return p;
}

D6CacheV1 capture(const D6PolicyPlanV1& p,const D6ReuseContextV1& c,const float* pos,const float* vel) {
    D6CacheV1 h;
    CHECK(api.reuse.capture(&p,&c,pos,vel,p.active.count,&h)==D6_REUSE_READY);
    CHECK(h.valid && h.size==sizeof(h) && h.version==D6PREP_ABI_V1 && h.context.substep==c.substep);
    return h;
}
D6CandidateV1 predict(const D6CacheV1& h,const D6PolicyPlanV1& p,const D6ReuseContextV1& c,
                      D6ReuseResult expected=D6_REUSE_READY) {
    D6CandidateV1 out,original;
    std::memset(&out,0x5a,sizeof(out));
    std::memcpy(&original,&out,sizeof(out));
    const auto status=api.reuse.predict(&h,&p,&c,&out);
    if (status!=expected) std::fprintf(stderr,"reuse status=%d expected=%d\n",int(status),int(expected));
    CHECK(status==expected);
    if (status==D6_REUSE_READY) {
        CHECK(out.version==D6PREP_ABI_V1 && out.size==sizeof(out));
        CHECK(out.count==p.active.count && out.substep==c.substep);
    } else {
        CHECK(std::memcmp(&out,&original,sizeof(out))==0);
        ++rejected;
    }
    return out;
}

void square() {
    // Actual D6 lock rows with a displaced B anchor. Rotating the body by pi
    // about X changes the off-diagonal weight from +1/2 to -1/2.
    auto x=defaults();
    x.desc.axis[0].motion=x.desc.axis[1].motion=D6_LOCKED;
    x.desc.frame[1].p={1,1,0};
    const auto a=plan(raw(x));
    x.body[1].q={1,0,0,0};
    const auto b=plan(raw(x));
    CHECK(a.active.count==2 && a.weights[1][0]==.5f && b.weights[1][0]==-.5f);
    const float pos[]={1,2},vel[]={2,-4};
    auto denied=context(0);
    D6CacheV1 unused={};
    CHECK(api.reuse.capture(&a,&denied,pos,vel,2,&unused)==D6_REUSE_UNSUPPORTED_PREPROCESSING);
    ++rejected;
    auto c=context(D6_REUSE_ALLOW_MIXED);
    auto h=capture(a,c,pos,vel);
    CHECK(!h.prepared && h.source_position[0]==2 && h.source_position[1]==2);
    CHECK(h.source_velocity[0]==0 && h.source_velocity[1]==-4);
    ++c.substep;
    predict(h,b,c,D6_REUSE_BASIS_CHANGED);
    const auto same=predict(h,a,c);
    CHECK(same.basis_inverted && same.basis_condition>1 && !same.moving_basis_predicted);
    CHECK(same.position[0]==1 && same.velocity[0]==2);

    c=context(D6_REUSE_ALLOW_MIXED|D6_REUSE_ALLOW_MOVING);
    h=capture(a,c,pos,vel);
    ++c.substep;
    predict(h,b,c,D6_REUSE_UNSUPPORTED_TRANSFORM);
    c=context(D6_REUSE_ALLOW_MIXED|D6_REUSE_ALLOW_MOVING|D6_REUSE_ALLOW_MOVING_MIXED);
    h=capture(a,c,pos,vel);
    ++c.substep;
    const auto changed=predict(h,b,c);
    CHECK(changed.basis_inverted && changed.moving_basis_predicted);
    CHECK(changed.position[0]==3 && changed.position[1]==2);
    CHECK(changed.velocity[0]==-2 && changed.velocity[1]==-4);
    auto bad=b;
    bad.weights[1][0]=0;
    predict(h,bad,c,D6_REUSE_TRANSFORM_MISMATCH);
    bad=b; bad.origin[0]=-1;
    predict(h,bad,c,D6_REUSE_INVALID_INPUT);
    h.source_velocity[0]=1;
    predict(h,b,c,D6_REUSE_INVALID_INPUT);
}

void rectangular() {
    // Controlled dependency, as in the original compaction tests. The shader
    // itself need not generate redundant locks. Production prep must prove
    // that the middle equality 2X-2*X is zero and remove that row alone.
    auto x=defaults();
    for (auto& axis:x.desc.axis) axis.motion=D6_LOCKED;
    auto rows=raw(x);
    CHECK(rows.count==3);
    rows.rows[1].linear0=rows.rows[1].linear1={2,0,0};
    rows.rows[2].linear0=rows.rows[2].linear1={1,1,0};
    const auto a=plan(rows,D6_PRE_ORTHOGONAL,true);
    const auto full=plan(rows);
    CHECK(a.active.count==2 && a.omitted==2 && a.origin[1]==2 && a.weights[1][0]==-1);
    CHECK(full.active.count==3 && full.response[1]==0);
    const float pos[]={2,3},vel[]={1,-3};
    const unsigned allow=D6_REUSE_ALLOW_MIXED|D6_REUSE_ALLOW_PREPARED;
    auto c=context(allow);
    auto h=capture(a,c,pos,vel);
    CHECK(h.prepared && h.source_position[0]==-1 && h.source_position[1]==0 && h.source_position[2]==3);
    CHECK(h.source_velocity[0]==4 && h.source_velocity[1]==0 && h.source_velocity[2]==-3);
    ++c.substep;
    const auto direct=predict(h,a,c);
    CHECK(direct.prepared_rows_reused && !direct.prepared_basis_changed && direct.velocity[1]==-3);
    auto reordered=rows;
    std::swap(reordered.rows[1],reordered.rows[2]);
    const auto b=plan(reordered,D6_PRE_ORTHOGONAL,true);
    CHECK(b.active.count==2 && b.omitted==4);
    predict(h,b,c,D6_REUSE_PREPARED_LAYOUT_CHANGED);

    c=context(allow|D6_REUSE_ALLOW_BASIS_CHANGE);
    h=capture(a,c,pos,vel);
    ++c.substep;
    const auto remap=predict(h,b,c);
    CHECK(remap.prepared_basis_changed && !remap.prepared_rows_reused);
    CHECK(std::fabs(remap.position[0]-2)<1e-5f && std::fabs(remap.velocity[1]+3)<1e-5f);
    const auto expanded=predict(h,full,c);
    CHECK(expanded.prepared_basis_changed && expanded.count==3 && expanded.prepared_basis_condition<=256);
    CHECK(std::fabs(expanded.position[0]-2)<1e-5f && std::fabs(expanded.velocity[2]+3)<1e-5f);

    // A nonzero coefficient on the disappearing row lies outside the new
    // image. Even if only ONE phase fails, reject both without projection.
    const float p[]={2,0,3},v[]={1,0,-3},outside[]={1,1,-3};
    --c.substep;
    const auto good=capture(full,c,p,v);
    const auto bad=capture(full,c,p,outside);
    ++c.substep;
    CHECK(predict(good,a,c).prepared_basis_changed);
    predict(bad,a,c,D6_REUSE_TRANSFORM_MISMATCH);

    // Scaling the exact zero row still represents the same Jacobian. Only
    // the transform loses rank or fails the original condition bound of 256.
    auto degenerate=full;
    degenerate.weights[1][0]=degenerate.weights[1][1]=0;
    predict(good,degenerate,c,D6_REUSE_SINGULAR_TRANSFORM);
    degenerate.weights[1][0]=-64; degenerate.weights[1][1]=32;
    predict(good,degenerate,c,D6_REUSE_ILL_CONDITIONED_TRANSFORM);
}

void boundsAndIdentity() {
    auto x=defaults();
    const auto empty=plan(raw(x),D6_PRE_LEGACY);
    x.desc.axis[0].drive={0,128,16,0,1};
    const auto a=plan(raw(x),D6_PRE_LEGACY);
    CHECK(a.active.count==1 && (a.active.rows[0].flags&D6_DRIVE_LIMIT));
    // Isolate the pure converter's current-bound projection. In a managed
    // joint a parameter revision would independently force cold admission.
    auto narrow=a.source;
    narrow.rows[0].min_impulse=-2;
    narrow.rows[0].max_impulse=4;
    const auto b=plan(narrow,D6_PRE_LEGACY);
    const float pos=1,vel=-2;
    auto c=context(0);
    const auto h=capture(a,c,&pos,&vel);
    ++c.substep;
    const auto clamped=predict(h,b,c);
    CHECK(clamped.position[0]==.5f && clamped.velocity[0]==-.25f);
    CHECK(clamped.position_clamped==1 && clamped.velocity_clamped==1);
    predict(D6CacheV1{},a,c,D6_REUSE_NO_HISTORY);
    predict(h,empty,c,D6_REUSE_TOPOLOGY_CHANGED);
    auto other=c; other.owner+=1ULL<<32; predict(h,a,other,D6_REUSE_IDENTITY_CHANGED);
    other=c; ++other.epoch; predict(h,a,other,D6_REUSE_IDENTITY_CHANGED);
    other=c; ++other.revision; predict(h,a,other,D6_REUSE_PARAMETERS_CHANGED);
    other=c; ++other.substep; predict(h,a,other,D6_REUSE_NONCONSECUTIVE_STEP);
    other=c; other.dt*=2; predict(h,a,other,D6_REUSE_TIME_STEP_CHANGED);
    other=c; other.flags=D6_REUSE_STORED_DELTA; predict(h,a,other,D6_REUSE_SOLVER_POLICY_CHANGED);
    other=c; other.flags=D6_REUSE_SINGLE_STAGE; predict(h,a,other,D6_REUSE_SOLVER_POLICY_CHANGED);
    auto mass=a; mass.metric.inverse_mass[1]=2;
    predict(h,mass,c,D6_REUSE_MASS_CHANGED);
    auto drive=a.source; drive.rows[0].velocity_target=1;
    predict(h,plan(drive,D6_PRE_LEGACY),c,D6_REUSE_ROW_SEMANTICS_CHANGED);

    c=context(D6_REUSE_SINGLE_STAGE);
    auto single=capture(a,c,nullptr,&vel);
    const auto zero=capture(empty,c,nullptr,nullptr);
    CHECK(single.source_position[0]==0 && single.source_velocity[0]==vel);
    const float nan=std::numeric_limits<float>::quiet_NaN();
    D6CacheV1 original;
    std::memcpy(&original,&single,sizeof(single));
    for (auto rc:{api.reuse.capture(&a,&c,&pos,&vel,1,&single),
                  api.reuse.capture(&a,&c,nullptr,&nan,1,&single),
                  api.reuse.capture(&a,&c,nullptr,nullptr,1,&single),
                  api.reuse.capture(&a,&c,nullptr,&vel,2,&single)}) {
        CHECK(rc==D6_REUSE_INVALID_INPUT);
        ++rejected;
    }
    CHECK(std::memcmp(&single,&original,sizeof(single))==0);
    ++c.substep;
    CHECK(predict(zero,empty,c).count==0);
    const auto seed=predict(single,b,c);
    CHECK(!seed.position_clamped && seed.position[0]==0 && seed.velocity[0]==-.25f);

    auto limit=defaults();
    limit.desc.axis[0].motion=D6_LIMITED;
    limit.body[1].p.x=1;
    const auto edge=plan(raw(limit),D6_PRE_SORT);
    limit.body[1].p.x=1.5f;
    const auto outside=plan(raw(limit),D6_PRE_SORT);
    CHECK(edge.active.count==2 && outside.active.count==2);
    const float totals[]={0,0};
    --c.substep;
    const auto history=capture(edge,c,nullptr,totals);
    ++c.substep;
    predict(history,outside,c,D6_REUSE_LIMIT_STATE_CHANGED);
}
}

int main(int argc,char** argv) try {
    CHECK(argc==2);
    void* handle=dlopen(argv[1],RTLD_NOW|RTLD_LOCAL);
    CHECK(handle);
    auto query=reinterpret_cast<D6QueryFn>(dlsym(handle,D6PREP_ENTRY));
    auto policy=reinterpret_cast<D6PolicyQueryFn>(dlsym(handle,D6_POLICY_ENTRY));
    CHECK(query && policy && query(D6PREP_ABI_V1,sizeof(prep),&prep)==D6_OK);
    CHECK(policy(D6PREP_ABI_V1,sizeof(api),&api)==D6_OK);
    CHECK(api.version==D6PREP_ABI_V1 && api.size==sizeof(api) && api.transform);
    CHECK(api.plan_bytes==sizeof(D6PolicyPlanV1) && api.metric_bytes==sizeof(D6MetricV1));
    const auto& r=api.reuse;
    CHECK(r.version==D6PREP_ABI_V1 && r.size==sizeof(r) && r.capture && r.predict);
    CHECK(r.context_bytes==sizeof(D6ReuseContextV1) && r.cache_bytes==sizeof(D6CacheV1));
    CHECK(r.candidate_bytes==sizeof(D6CandidateV1));
    square();
    rectangular();
    boundsAndIdentity();
    CHECK(dlclose(handle)==0);
    std::printf("REUSE PASS square=1 compact=1 basis_change=1 clamps=2 single_stage=1 rejected=%u\n",rejected);
    return 0;
} catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); return 1; }
