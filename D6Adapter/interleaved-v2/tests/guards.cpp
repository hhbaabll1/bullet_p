#include <d6i/host.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include "world_fixture.hpp"

namespace {
D6THostV2 phases{};
D6CHostV2 cache{};
constexpr unsigned mixed=unsigned(D6T_NATIVE)|unsigned(D6T_INTERLEAVED);
struct Stop final:btSolverHooks {
    int stopped=0;
    btSolverRowKey identify(const btTypedConstraint& c,int i)override {
        return {uint64_t(uintptr_t(&c)),unsigned(i)+1};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch&)override {
        if(e.backend==BT_HOOK_SI && e.phase==BT_HOOK_VELOCITY && e.kind==BT_HOOK_BEFORE){
            ++stopped;return false;
        }
        return true;
    }
};
struct Call {
    H w;
    D6TOptionsV2 o;
    D6Status run(){return phases.step(w,&o,sizeof o,&step,sizeof step);}
    static int invoke(void* ptr){return static_cast<Call*>(ptr)->run()==D6_OK?1:-1;}
};
unsigned rejects=0,warm=0,cold=0;
void test(){
    Case f;
    auto& sim=f.sim;
    auto& info=sim.getSolverInfo();
    info.m_numIterations=9;
    sim.setTgsIterations(2,1);sim.setTgsNativeFloatArithmetic(false);
    f.d.desc.axis[0].motion=D6_FREE;
    f.d.desc.axis[0].drive={0,128,4,0,1};f.d.desc.axis[0].target_velocity=16;
    f.create();
    btRigidBody b(1,nullptr,&f.shape,btVector3(1,1,1)),d(1,nullptr,&f.shape,btVector3(1,1,1));
    for(auto* x:{&b,&d}){
        x->setFlags(0);x->setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(x,1,0);
    }
    auto id=btTransform::getIdentity();
    btPoint2PointConstraint point(f.body,b,zero,zero);
    btPhysXFixedConstraint fixed(f.body,d,id,id);
    OK(d6::addBulletPGS(sim,point,true));OK(d6::addPhysXTGS(sim,fixed,true));
    D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,7,0};
    OK(cache.configure(f.w,f.j,&opt,sizeof opt));
    const D6TOptionsV2 paired{D6T_ABI_V2,sizeof paired,2,2,mixed|D6T_WARM|D6T_RESTART,0};
    Call call{f.w,paired};
    auto& o=call.o;
    D6TTraceV2 tr{};
    D6CReportV2 report{};
    auto reject=[&](const char* name){
        const int rc=call.run();
        std::fprintf(out,"%s,%d,0,0,0\n",name,rc);
        CHECK(rc!=D6_OK && info.m_numIterations==9);++rejects;
        o=paired;
    };
    auto accept=[&](const char* name,int hit,unsigned rounds){
        OK(call.run());OK(phases.read(f.w,f.j,&tr,sizeof tr));
        OK(cache.report(f.w,f.j,&report,sizeof report));
        std::fprintf(out,"%s,0,%u,%u,%d\n",name,tr.position_seed_rows,tr.velocity_seed_rows,
            sim.getInterleavedIterationCount());
        CHECK(info.m_numIterations==9 && sim.getInterleavedIterationCount()==int(rounds));
        CHECK(tr.position_seed_rows==unsigned(hit && o.position_iterations));
        CHECK(tr.velocity_seed_rows==unsigned(hit));
        CHECK(tr.position_seed_rows==report.position_seed_rows && tr.velocity_seed_rows==report.velocity_seed_rows);
        if(hit)++warm;else ++cold;
    };
    o.flags&=~D6T_NATIVE;reject("missing_native");
    o.flags|=D6T_CONTACTS;reject("contact_flags");
    OK(h.control(f.w,f.j,D6X_DISABLE));reject("no_d6");OK(h.control(f.w,f.j,D6X_ENABLE));
    o.position_iterations=0;reject("restart_without_position");
    o.velocity_iterations=0;reject("zero_velocity");
    info.m_splitImpulse=true;reject("split");info.m_splitImpulse=false;
    info.m_solverMode=SOLVER_USE_WARMSTARTING;reject("native_warm");
    info.m_solverMode=SOLVER_RANDMIZE_ORDER;reject("random");info.m_solverMode=0;
    point.setOverrideNumSolverIterations(6);reject("per_joint");point.setOverrideNumSolverIterations(-1);
    fixed.setEnabled(false);reject("no_tgs");fixed.setEnabled(true);
    b.setLinearFactor(btVector3(1,0,0));reject("linear_factor");b.setLinearFactor(btVector3(1,1,1));
    b.setCcdMotionThreshold(.1f);reject("ccd");b.setCcdMotionThreshold(0);
    o.position_iterations=3;reject("wrong_position_budget");
    accept("first",0,3);accept("repeat",1,3);
    sim.setTgsIterations(2,3);accept("long_tgs",0,4);accept("repeat_long",1,4);
    sim.setTgsNativeFloatArithmetic(true);accept("change_math",0,4);accept("repeat_math",1,4);
    point.setEnabled(false);accept("disable_point",0,4);accept("without_point",1,4);
    point.setEnabled(true);accept("enable_point",0,4);
    btPhysXFixedConstraint other(b,d,id,id);
    OK(d6::addPhysXTGS(sim,other,true));accept("extra_tgs",0,4);accept("repeat_extra",1,4);
    sim.removeConstraint(&other);accept("remove_tgs",0,4);
    OK(h.reroute(f.w,f.j,D6X_TGS));reject("wrong_backend");
    OK(h.step(f.w,&step,sizeof step));
    OK(h.reroute(f.w,f.j,D6X_PGS));accept("return_pgs",0,4);accept("repeat_pgs",1,4);
    Stop stop;
    CHECK(btRunWithSolverHooks(sim,stop,Call::invoke,&call)<0 && stop.stopped==1);
    CHECK(phases.read(f.w,f.j,&tr,sizeof tr)==D6X_NO_SAMPLE);
    CHECK(cache.report(f.w,f.j,&report,sizeof report)==D6X_NO_SAMPLE);
    accept("retry_after_cancel",0,4);accept("steady",1,4);
    o.position_iterations=0;o.velocity_iterations=1;o.flags=mixed|D6T_WARM;
    accept("single",0,1);accept("repeat_single",1,1);
    o=paired;accept("return_paired",0,4);
    f.floor.setCenterOfMassTransform(f.body.getCenterOfMassTransform());sim.addRigidBody(&f.floor);
    reject("active_collision");sim.removeRigidBody(&f.floor);
    btPhysXCpuSceneSettings cpu;cpu.m_enabled=true;
    CHECK(sim.getContactRouting().setCpuSceneSettings(cpu).isOk());reject("cpu_scene");
    sim.removeConstraint(&fixed);sim.removeConstraint(&point);
    sim.removeRigidBody(&d);sim.removeRigidBody(&b);f.close();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"case,status,position_seeds,velocity_seeds,overlap\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    test();
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("CROSS GUARDS PASS reject=%u warm=%u cold=%u abort=1\n",rejects,warm,cold);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"cross guards rejects=%u warm=%u cold=%u %s\n",rejects,warm,cold,e.what());
    return 1;
}
