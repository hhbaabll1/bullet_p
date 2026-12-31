// Independent D6J row and D6T writeback observations of D6H phase boundaries.
#include <d6h/host.h>
#include <d6w/host.h>
#include <d6t/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

namespace {
using H=D6XHandle;
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" " #x);}while(0)
#define OK(x) do{const auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::to_string(__LINE__)+" " #x " rc="+std::to_string(rc_));}while(0)
D6XApiV2 api{};
D6XHostV2 host{};
D6JHostV2 rows{};
D6CHostV2 cache{};
D6THostV2 phases{};
D6HHostV2 h{};
D6WHostV2 warm{};
H session=0;
FILE* out=nullptr;
unsigned current=0,count=0,checks=0,nonFloatP=0,nonFloatV=0;
const char* stage="init";

// In this fixture B is the only dynamic body and there is no other row or
// external constraint. Each fresh phase starts with an empty delta velocity.
void delta(const D6JSampleV2& sample,double initial) {
    const auto& x=sample.input;
    CHECK(x.previous==initial && x.policy==current && (x.movable&2u));
    CHECK(x.scale[1]==1 && x.linear_factor[1][0]==1 && std::abs(x.linear[1][0])==1);
    const double projection=x.linear[1][0]*x.inv_mass[1][0];
    const double expected=current==D6J_SOURCE32
        ? double(float(float(x.linear[1][0])*float(x.inv_mass[1][0]))*float(initial))
        : projection*initial;
    CHECK(x.delta_linear[1][0]==expected);
    CHECK(x.delta_linear[1][1]==0 && x.delta_linear[1][2]==0);
    for(double value:x.delta_angular[1])CHECK(value==0);
    ++checks;
}

double add(double a,double b) {
    return current==D6J_SOURCE32?double(float(a)+float(b)):a+b;
}
double component(const D6JSampleV2& row,unsigned k,bool end){
    if(end)return k<3?row.result.new_linear[1][k]:row.result.new_angular[1][k-3];
    return k<3?row.input.delta_linear[1][k]:row.input.delta_angular[1][k-3];
}

void run(unsigned policy) {
    current=policy;
    const btVector3 one(1,1,1),zero(0,0,0);
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broad;
    btSphereShape sphere(.125f);
    // Both this mass and the second mass have the same FP32 representation.
    const double offset=std::ldexp(1.,-30);
    btRigidBody b(btScalar(3.+offset),nullptr,&sphere,one);
    d6x::World world(&dispatcher,&broad,&config);
    H w=0,id=0,j=0;
    OK(world.bind(w));world.setGravity(zero);
    auto& si=world.getSolverInfo();
    si.m_numIterations=4;si.m_splitImpulse=false;si.m_solverMode=0;
    si.m_leastSquaresResidualThreshold=-1;
    btTransform pose=btTransform::getIdentity();
    pose.setOrigin(btVector3(.03125,0,0));
    b.setCenterOfMassTransform(pose);b.setInterpolationWorldTransform(pose);
    b.setFlags(0);b.setActivationState(DISABLE_DEACTIVATION);
    b.setLinearVelocity(btVector3(.125,0,0));
    world.addRigidBody(&b,1,0);OK(world.track(b,id));

    D6InputV1 defaults{};OK(api.defaults(session,&defaults,sizeof defaults));
    D6XJointV2 q{};
    q.version=D6X_ABI_V2;q.size=sizeof q;q.id=71;q.backend=D6X_PGS;
    q.frame_space[0]=D6X_FRAME_WORLD;q.frame_space[1]=D6X_FRAME_COM;
    q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();q.bodies[1]=id;
    q.desc=defaults.desc;q.desc.axis[0].motion=D6_LOCKED;q.desc.preprocessing=D6_PRE_LEGACY;
    OK(rows.create(session,w,&q,sizeof q,0,policy,&j));
    OK(rows.capture(w,j,4));
    D6COptionsV2 options{D6C_ABI_V2,sizeof options,D6C_SNAPSHOT|D6C_CACHE|D6C_APPLY,0};
    OK(warm.configure(w,j,&options,sizeof options));
    D6TOptionsV2 opt{D6T_ABI_V2,sizeof opt,2,2,D6T_WARM|D6T_RESTART,0};
    D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,1./128};
    double priorP=0,priorV=0;
    unsigned pLow=0,vLow=0,distinct=0,frame=0;
    const double half=std::ldexp(1.,policy==D6J_SOURCE32?-24:-53);
    bool witness=false;
    auto advance=[&](const char* name,bool accepted,int reason=-1) {
        stage=name;
        frame+=tick.substeps;
        const bool restart=opt.flags&D6T_RESTART;
        const bool enabled=options.flags&D6C_CACHE;
        const bool seeded=accepted && (opt.flags&D6T_WARM) && (options.flags&D6C_APPLY);
        const btScalar force=witness?btScalar(half/tick.dt):btScalar(4.+frame+offset);
        // Keep inverse inertia fixed during cache acceptance tests. Exercise
        // torque separately below, including an anisotropic rejection.
        const btScalar torque=frame<12?btScalar(0):btScalar(.25+frame/16.+offset);
        const auto initialLinear=b.getLinearVelocity(),initialAngular=b.getAngularVelocity();
        const btScalar initialX=b.getCenterOfMassPosition().x();
        b.applyCentralForce(btVector3(force,0,0));
        b.applyTorque(btVector3(torque,0,0));
        OK(h.step(w,&opt,sizeof opt,&tick,sizeof tick));
        D6TTraceV2 tr{};
        OK(phases.read(w,j,&tr,sizeof tr));
        CHECK(tr.count==1 && tr.completed==frame && tr.flags==opt.flags && tr.integrated==2);
        CHECK(tr.position_iterations==2 && tr.velocity_iterations==2);
        D6HTraceV2 view{};
        OK(h.read(w,j,&view,sizeof view));
        CHECK(view.body[1].mask==127 && view.body[0].mask==0);CHECK(view.policy==policy && view.body[1].bytes==(policy==D6J_SOURCE32?4u:8u));
        CHECK(view.phase.completed==tr.completed && view.phase.flags==tr.flags && view.phase.count==1);
        const auto& row=tr.rows[0];
        CHECK(view.phase.rows[0].position_initial==row.position_initial && view.phase.rows[0].velocity_initial==row.velocity_initial);
        CHECK(view.phase.rows[0].position_total==row.position_total && view.phase.rows[0].velocity_total==row.velocity_total);
        CHECK(tr.position_seed_rows==unsigned(seeded));
        CHECK(tr.velocity_seed_rows==unsigned(seeded && restart));
        const double p=seeded?priorP:0;
        const double v=seeded && restart?priorV:0;
        CHECK(row.position_initial==p);
        CHECK(row.velocity_initial==(restart?v:row.position_total));
        D6JSampleV2 a{},z{};
        OK(rows.read(w,j,0,&a,sizeof a));
        OK(rows.read(w,j,2,&z,sizeof z));
        CHECK(a.total==4 && z.total==4 && a.row==0 && z.row==0);
        delta(a,p);
        if(restart)delta(z,v);
        else CHECK(z.input.previous==row.position_total);
        D6JSampleV2 pe{},ve{};
        OK(rows.read(w,j,1,&pe,sizeof pe));
        OK(rows.read(w,j,3,&ve,sizeof ve));
        CHECK(pe.result.stored==row.position_total && ve.result.stored==row.velocity_total);
        const auto& m=view.body[1].sample;
        for(unsigned k=0;k<6;++k){
            const unsigned axis=k%3;
            for(unsigned slot=0;slot<7;++slot)CHECK(std::isfinite(m[slot][k]));
            CHECK(m[2][k]==component(a,k,false) && m[3][k]==component(pe,k,true));
            CHECK(m[4][k]==(restart?0:m[3][k]));
            CHECK(m[5][k]==component(z,k,false) && m[6][k]==component(ve,k,true));
            if(!restart || !seeded)CHECK(m[5][k]==m[4][k]);
            if(k!=0)CHECK(m[3][k]==0 && m[6][k]==0);
            const double pos=add(add(m[0][k],m[1][k]),m[3][k]);
            const double fin=add(add(m[0][k],m[6][k]),m[1][k]);
            CHECK(pos==(k<3?tr.position_linear[1][axis]:tr.position_angular[1][axis]));
            CHECK(fin==(k<3?tr.final_linear[1][axis]:tr.final_angular[1][axis]));
            CHECK(pos==(k<3?view.phase.position_linear[1][axis]:view.phase.position_angular[1][axis]));
            CHECK(fin==(k<3?view.phase.final_linear[1][axis]:view.phase.final_angular[1][axis]));
            CHECK(fin==(k<3?b.getLinearVelocity()[axis]:b.getAngularVelocity()[axis]));
            if(tick.substeps==1){
                const double base=k<3?initialLinear[axis]:initialAngular[axis];
                CHECK(add(m[0][k],0)==add(base,0));
            }
        }
        if(tick.substeps==1){
            // Unit principal inertia about X, no gyro or damping. Position
            // impulse must affect integration only, never final momentum.
            const double tol=32*half;
            const double dv=double(force)*b.getInvMass()*tick.dt;
            const double dw=double(torque)*tick.dt;
            CHECK(std::abs(m[1][0]-dv)<=tol*std::abs(dv));
            CHECK(std::abs(m[1][3]-dw)<=tol*std::abs(dw));
            const double change=double(b.getLinearVelocity().x())-initialLinear.x();
            const double reaction=ve.input.linear[1][0]*row.velocity_total*b.getInvMass();
            CHECK(std::abs(change-dv-reaction)<=tol*(1+std::abs(row.position_total)+std::abs(priorP)+std::abs(priorV)));
            CHECK(std::abs(double(b.getAngularVelocity().x())-initialAngular.x()-dw)<=tol);
            CHECK(b.getCenterOfMassPosition().x()==initialX+btScalar(tr.position_linear[1][0])*btScalar(tick.dt));
        }
        if(witness){
            // At unit mass with zero error the row cancels the base speed.
            // (1 + half-ulp) - 1 == 0 but (1 - 1) + half-ulp == half-ulp.
            CHECK(m[0][0]==1 && m[1][0]==half && m[3][0]==-1 && m[6][0]==-1);
            CHECK(tr.position_linear[1][0]==0 && tr.final_linear[1][0]==half);
        }
        D6CReportV2 legacy{};
        const auto status=cache.report(w,j,&legacy,sizeof legacy);
        if(enabled){
            CHECK(status==D6_OK && legacy.capture==D6_REUSE_READY);
            CHECK((legacy.admission==D6_REUSE_READY)==accepted);
            if(reason>=0)CHECK(legacy.admission==reason);
            CHECK(legacy.position_seed_rows==tr.position_seed_rows && legacy.velocity_seed_rows==tr.velocity_seed_rows);
            CHECK(legacy.seed[0]==p);
            D6WTraceV2 t{};OK(warm.read(w,j,&t,sizeof t));
            CHECK(t.policy==policy && t.cache_bytes==(policy==D6J_SOURCE32?4u:8u));
            CHECK(t.count==1 && t.source_count==1 && t.phases==(D6P_POSITION|D6P_VELOCITY));
            CHECK(t.active[1][0]==row.position_total && t.active[2][0]==row.velocity_total);
            CHECK(t.source[1][0]==row.position_total && t.source[2][0]==row.velocity_total);
            CHECK(t.seed[0][0]==p && t.seed[1][0]==v);
            if(seeded){
                CHECK(t.candidate[0][0]==priorP && t.candidate[1][0]==priorV);
                if(restart){
                    distinct+=p!=v && p!=0 && v!=0;
                    pLow+=p!=double(float(p));
                    vLow+=v!=double(float(v));
                }
            }
        }else CHECK(status==D6X_NO_SAMPLE);
        std::fprintf(out,"%zu,%u,%s,%u,%u,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                     sizeof(btScalar),policy,name,opt.flags,options.flags,enabled?int(legacy.admission):-1,
                     priorP,priorV,row.position_initial,row.velocity_initial,row.position_total,row.velocity_total,
                     a.input.delta_linear[1][0],z.input.delta_linear[1][0],tick.substeps,
                     m[0][0],m[1][0],m[3][0],m[4][0],m[6][0],tr.position_linear[1][0],tr.final_linear[1][0],
                     m[0][3],m[1][3],tr.final_angular[1][0]);
        priorP=row.position_total;priorV=row.velocity_total;
        ++count;
    };
    advance("cold",false);
    advance("restart",true);
    OK(cache.clear(w,j));
    advance("clear",false,D6_REUSE_NO_HISTORY);
    advance("recaptured",true);
    tick.dt=sizeof(btScalar)==8?1./128+std::ldexp(1.,-41):1./256;
    advance("dt",false,D6_REUSE_TIME_STEP_CHANGED);
    b.setMassProps(btScalar(sizeof(btScalar)==8?3.+2*offset:4.),one);b.updateInertiaTensor();
    advance("mass",false,D6_REUSE_MASS_CHANGED);
    advance("fresh-mass",true);
    opt.flags=D6T_WARM;
    advance("carry-cold",false);
    advance("carry",true);
    opt.flags=D6T_RESTART;
    advance("warm-off",false);
    advance("warm-off-history",true);
    options.flags=D6C_SNAPSHOT;
    OK(warm.configure(w,j,&options,sizeof options));
    opt.flags=D6T_WARM|D6T_RESTART;
    advance("snapshot-only",false);
    advance("still-no-cache",false);
    tick.substeps=3;
    advance("multi-restart",false);
    opt.flags=D6T_WARM;
    advance("multi-carry",false);
    tick.substeps=1;tick.dt=1./128;
    opt.flags=D6T_RESTART;
    b.setMassProps(btScalar(1),one);
    pose.setIdentity();b.setCenterOfMassTransform(pose);b.setInterpolationWorldTransform(pose);
    b.setLinearVelocity(btVector3(1,0,0));b.setAngularVelocity(zero);
    b.updateInertiaTensor();witness=true;
    advance("half-ulp",false);
    options.flags=D6C_SNAPSHOT|D6C_CACHE|D6C_APPLY;
    OK(warm.configure(w,j,&options,sizeof options));
    opt.flags=D6T_WARM|D6T_RESTART;
    witness=false;
    b.setMassProps(btScalar(1),btVector3(1,2,4));b.updateInertiaTensor();
    b.setAngularVelocity(btVector3(1,0,0));
    advance("spin-cold",false);
    advance("spin-reject",false,D6_REUSE_MASS_CHANGED);
    CHECK(distinct>0);
    if(policy==D6J_SOURCE32)CHECK(!pLow && !vLow);
    else CHECK(pLow && vLow);
    nonFloatP+=pLow;nonFloatV+=vLow;
    OK(host.destroy(w,j));OK(world.untrack(id));world.removeRigidBody(&b);OK(world.unbind());
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"width,policy,case,phase_flags,cache_flags,admission,previous_p,previous_v,initial_p,initial_v,total_p,total_v,delta_p,delta_v,substeps,base,external,end_p,reset,end_v,position,final,angular_base,angular_external,angular_final\n");
    H module=0;
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    OK(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof warm,&warm));
    OK(api.extension(session,D6H_EXT_HOST,D6H_ABI_V2,sizeof h,&h));
    run(D6J_SOURCE32);
    if(sizeof(btScalar)==8){run(D6J_MIXED64);run(D6J_HOST64);}
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("FP8 PHASE PASS host=%zu frames=%u delta_checks=%u low_position=%u low_velocity=%u\n",
                sizeof(btScalar),count,checks,nonFloatP,nonFloatV);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"FP8 phase policy=%u case=%s %s\n",current,stage,e.what());return 1;
}
