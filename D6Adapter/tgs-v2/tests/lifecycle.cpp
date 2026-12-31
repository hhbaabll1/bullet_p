// Observe the prepared row and the first physical velocity separately.
// In 3B the Bullet row consumes that velocity before the first TGS visit.
#include <d6i/host.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include "world_fixture.hpp"

namespace {
D6CHostV2 cache{};
const char* label="init";
unsigned cpu=0,native=0,mixed=0;
unsigned worlds=0,cold=0,warm=0,topology=0,policy=0,aborts=0,breaks=0;
bool near(double x,double y){return std::abs(x-y)<3e-6;}

struct Record {
    unsigned prepared=0,before=0,after=0,si=0;
    bool consumed=false;
    double preceding=0;
    double base=0,axis=0,firstVelocity=0,first=0,last=0;
};
struct Watch final:btSolverHooks {
    const btTypedConstraint *owner=nullptr,*point=nullptr;
    Record rows[3]{};
    bool cancel=false,stopped=false;
    btSolverRowKey identify(const btTypedConstraint& a,int source)override{
        if(source)return {};
        if(&a==owner)return {1,1};
        if(&a==point)return {2,1};
        // CPU TGS can visit a dynamic pair before the world-anchored
        // motor. Observe the first consumer and replay any earlier pairs.
        if(cpu && !point)return {uint64_t(uintptr_t(&a)),1};
        return {};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& batch)override{
        if(!e.substep || e.substep>3 || batch.size()!=1)return false;
        auto& v=rows[e.substep-1];
        btSolverRowSample x;
        if(!batch.read(0,x))return false;
        if(e.kind==BT_HOOK_BEFORE && !v.consumed){
            v.firstVelocity=x.velocity[x.key.owner==1?1:0].x();
            v.consumed=true;
        }
        if(x.key.owner>2){
            if(!v.before && e.kind==BT_HOOK_AFTER)v.preceding+=x.linear[0].x()*x.impulse;
            return true;
        }
        if(x.key.owner==2){
            if(e.backend!=BT_HOOK_SI)return false;
            if(e.kind==BT_HOOK_BEFORE)++v.si;
            return true;
        }
        if(e.backend!=BT_HOOK_TGS || x.key.owner!=1)return false;
        if(e.kind==BT_HOOK_PREPARED){
            if(v.prepared++ || x.impulse!=0)return false;
            v.base=x.velocity[1].x();v.axis=x.linear[1].x();
        }
        if(e.kind==BT_HOOK_BEFORE){
            if(!v.prepared || v.before!=v.after || int(v.before)!=e.iteration)return false;
            if(!v.before){
                if(e.phase!=BT_HOOK_POSITION)return false;
                v.first=x.impulse;
                if(!point && !near(x.velocity[1].x(),v.firstVelocity+v.preceding))return false;
            }else if(x.impulse!=v.last)return false;
            ++v.before;
            if(cancel && e.phase==BT_HOOK_VELOCITY){stopped=true;return false;}
        }
        if(e.kind==BT_HOOK_AFTER){++v.after;v.last=x.impulse;}
        return true;
    }
};
struct Drive {
    H w;
    D6XStepV2 tick;
    D6Status result=D6_OK;
    static int call(void* p){
        auto& d=*static_cast<Drive*>(p);
        d.result=h.step(d.w,&d.tick,sizeof d.tick);
        return d.result==D6_OK?int(d.tick.substeps):-1;
    }
};

void run(){
    Case f;
    auto& sim=f.sim;
    sim.setTgsIterations(2,1);sim.setTgsNativeFloatArithmetic(native!=0);
    if(cpu){
        btPhysXCpuSceneSettings settings;settings.m_enabled=true;
        CHECK(sim.getContactRouting().setCpuSceneSettings(settings).isOk());
    }
    f.d.backend=D6X_TGS;
    f.d.desc.limits_are_forces=1;
    f.d.desc.axis[0].motion=D6_FREE;
    f.d.desc.axis[0].drive={0,128,4,0,1};f.d.desc.axis[0].target_velocity=16;
    f.create();
    auto* d6owner=sim.getConstraint(0);
    const btVector3 one(1,1,1);
    const auto id=btTransform::getIdentity();
    btRigidBody b(1,nullptr,&f.shape,one),d(1,nullptr,&f.shape,one),e(1,nullptr,&f.shape,one);
    for(auto* x:{&b,&d,&e}){
        x->setFlags(0);x->setActivationState(DISABLE_DEACTIVATION);sim.addRigidBody(x,1,0);
    }
    // Keep the previous objects alive. Replacement changes only identity,
    // even the body addresses and number of active rows remain the same.
    btPhysXFixedConstraint first(f.body,d,id,id),second(f.body,d,id,id),extra(f.body,e,id,id);
    btPoint2PointConstraint point(f.body,b,zero,zero),other(f.body,b,zero,zero);
    btPoint2PointConstraint* active=mixed?&point:nullptr;
    OK(d6::addPhysXTGS(sim,first,true));
    if(active)OK(d6::addBulletPGS(sim,*active,true));
    D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,7,0};
    OK(cache.configure(f.w,f.j,&opt,sizeof opt));
    D6CReportV2 prev{};
    D6CSnapshotV2 snapshot{};
    auto missing=[&](){
        D6CReportV2 report{};
        CHECK(cache.report(f.w,f.j,&report,sizeof report)==D6X_NO_SAMPLE);
        CHECK(cache.snapshot(f.w,f.j,&snapshot,sizeof snapshot)==D6X_NO_SAMPLE);
    };
    double history=0;
    unsigned positions=2;
    auto advance=[&](const char* name,int reason,unsigned count=1){
        label=name;
        Watch observer;observer.owner=d6owner;observer.point=active;
        Drive drive{f.w,step};drive.tick.substeps=count;
        const int rc=btRunWithSolverHooks(sim,observer,Drive::call,&drive);
        OK(drive.result);CHECK(rc==int(count));
        D6CReportV2 report{};
        OK(cache.report(f.w,f.j,&report,sizeof report));
        OK(cache.snapshot(f.w,f.j,&snapshot,sizeof snapshot));
        CHECK(report.context.owner==f.j && report.backend==D6X_TGS && report.cpu==cpu && report.native_float==native);
        CHECK(report.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2));
        CHECK(report.position_iterations==positions && report.velocity_iterations==1);
        CHECK(report.capture==D6_REUSE_READY && report.active_count==1 && !report.velocity_seed_rows);
        CHECK(snapshot.map.active_count==1 && snapshot.map.phases==(D6P_POSITION|D6P_VELOCITY));
        if(count>1)CHECK(report.context.substep==prev.context.substep+count);
        const bool hit=reason==D6_REUSE_READY;
        for(unsigned i=0;i<count;++i){
            const auto& v=observer.rows[i];
            std::fprintf(out,"%u,%u,%u,%s,%u,%d,%d,%u,%u,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                mixed,cpu,native,name,i+1,reason,int(report.admission),v.before,v.si,
                v.base,v.firstVelocity,v.first,v.last,report.seed[0]);
            CHECK(v.prepared==1 && v.before==positions+1 && v.after==v.before);
            CHECK(bool(v.si)==bool(mixed) && std::abs(v.axis)==1);
            CHECK(near(v.first,hit?history:0));
            // Unit mass and no loads. The first consumer must see precisely
            // one increment, including when the first consumer is native SI.
            CHECK(v.consumed && near(v.firstVelocity,v.base+v.axis*v.first));
            CHECK(near(std::abs(v.last),4*step.dt));
            history=v.last;
            if(hit)++warm;else ++cold;
        }
        CHECK(near(report.seed[0],observer.rows[count-1].first));
        CHECK(near(snapshot.map.active[1][0],history) && near(snapshot.map.active[2][0],history));
        CHECK((report.admission==D6_REUSE_READY)==hit);
        if(reason>=0)CHECK(int(report.admission)==reason);
        CHECK(report.position_seed_rows==unsigned(hit) && report.nonzero_seed_rows==unsigned(hit));
        if(reason==D6_REUSE_TOPOLOGY_CHANGED){CHECK(report.had_history);++topology;}
        if(reason==D6_REUSE_SOLVER_POLICY_CHANGED){CHECK(report.had_history);++policy;}
        prev=report;
    };
    auto transition=[&](const char* name,int reason){
        advance(name,reason);advance("steady",D6_REUSE_READY);
    };
    transition("start",D6_REUSE_NO_HISTORY);
    sim.removeConstraint(&first);OK(d6::addPhysXTGS(sim,second,true));
    transition("replace_fixed",D6_REUSE_TOPOLOGY_CHANGED);
    OK(d6::addPhysXTGS(sim,extra,true));transition("add_fixed",D6_REUSE_TOPOLOGY_CHANGED);
    sim.removeConstraint(&extra);transition("remove_fixed",D6_REUSE_TOPOLOGY_CHANGED);
    if(mixed){
        sim.removeConstraint(active);active=&other;OK(d6::addBulletPGS(sim,*active,true));
        transition("replace_point",D6_REUSE_TOPOLOGY_CHANGED);
        sim.getSolverInfo().m_numIterations=5;
        transition("si_budget",D6_REUSE_SOLVER_POLICY_CHANGED);
    }
    if(!mixed){
        sim.getSolverInfo().m_numIterations=5;
        advance("unused_si_budget",D6_REUSE_READY);
    }
    positions=4;sim.setTgsIterations(positions,1);
    transition("tgs_budget",D6_REUSE_SOLVER_POLICY_CHANGED);
    sim.setTgsLengthScale(2);transition("length",D6_REUSE_SOLVER_POLICY_CHANGED);
    sim.setTgsBiasCoefficient(.375f);transition("bias",D6_REUSE_SOLVER_POLICY_CHANGED);
    CHECK(sim.setTgsVelocityLimits(64,128).isOk());transition("limits",D6_REUSE_SOLVER_POLICY_CHANGED);
    f.body.setMassProps(1,btVector3(2,3,4));f.body.updateInertiaTensor();
    transition("inertia",D6_REUSE_MASS_CHANGED);
    auto pose=f.body.getCenterOfMassTransform();
    pose.setOrigin(pose.getOrigin()+btVector3(.002f,0,0));f.body.setCenterOfMassTransform(pose);
    transition("teleport",D6_REUSE_EXTERNAL_POSE_CHANGED);
    CHECK(h.reroute(f.w,f.j,0xffffu)!=D6_OK);
    advance("invalid_route",D6_REUSE_READY);
    OK(h.reroute(f.w,f.j,D6X_PGS));missing();
    OK(h.step(f.w,&step,sizeof step));
    D6CReportV2 side{};OK(cache.report(f.w,f.j,&side,sizeof side));
    CHECK(side.route==D6X_ROUTE_3A && !side.had_history && !side.nonzero_seed_rows);
    OK(h.reroute(f.w,f.j,D6X_TGS));missing();
    for(int i=0;i<sim.getNumConstraints();++i){
        auto* p=sim.getConstraint(i);if(p!=&second && p!=active)d6owner=p;
    }
    transition("return_tgs",-1);
    advance("three_steps",D6_REUSE_READY,3);

    label="cancel";
    Watch stop;stop.owner=d6owner;stop.point=active;stop.cancel=true;
    Drive cancel{f.w,step};
    CHECK(btRunWithSolverHooks(sim,stop,Drive::call,&cancel)<0 && stop.stopped);
    missing();++aborts;
    transition("retry",-1);
    label="break";
    OK(h.thresholds(f.w,f.j,.001,.001));OK(h.step(f.w,&step,sizeof step));
    D6XJointInfoV2 info{};OK(h.info(f.w,f.j,&info,sizeof info));CHECK(info.broken);
    missing();++breaks;
    OK(h.control(f.w,f.j,D6X_REPAIR));OK(h.thresholds(f.w,f.j,1e8,1e8));
    OK(h.control(f.w,f.j,D6X_ENABLE));transition("repair",-1);

    if(active)sim.removeConstraint(active);
    sim.removeConstraint(&second);
    for(auto* x:{&b,&d,&e})sim.removeRigidBody(x);
    f.close();++worlds;
}
}

int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"mixed,cpu,native,case,substep,expected,admission,tgs_sweeps,si_sweeps,base,first_velocity,first_impulse,last_impulse,reported_seed\n");
    H mod=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&mod));OK(api.acquire(mod,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    for(mixed=0;mixed<2;++mixed)for(cpu=0;cpu<2;++cpu)for(native=0;native<2;++native)run();
    CHECK(worlds==8 && cold==112 && warm==148 && topology==28 && policy==36 && aborts==8 && breaks==8);
    OK(api.release(session));OK(api.close(mod));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("TGS LIFECYCLE PASS worlds=%u cold=%u warm=%u topology=%u policy=%u abort=%u repair=%u\n",
        worlds,cold,warm,topology,policy,aborts,breaks);
    return 0;
}catch(const std::exception& ex){
    std::fprintf(stderr,"tgs lifecycle mixed=%u cpu=%u native=%u case=%s %s\n",mixed,cpu,native,label,ex.what());
    return 1;
}
