// A motor between two dynamic bodies. B has unit mass and inertia and
// no other constraint. Its measured momentum is an independent reference
// for the signed impulse, including a substep that breaks the motor.
#include <d6l/host.h>
#include <d6f/host.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include "world_fixture.hpp"

namespace {
D6LHostV2 life{};
D6THostV2 phases{};
D6CHostV2 cache{};
const btVector3 one(1,1,1);
const char* path="init";
const char* kind="";
const char* stage="";
unsigned worlds=0,records=0,broken=0,repaired=0,wraps=0,hidden=0,offcentre=0;
void near(double x,double y){
    if(!(std::abs(x-y)<3e-5)){
        std::fprintf(stderr,"actual %.14g expected %.14g ",x,y);
        CHECK(false);
    }
}
enum Test { Force, Torque, Offset, Mask };
void checkRoute(unsigned route,Test test){
    const bool si=route==D6X_ROUTE_1 || route==D6X_ROUTE_3A;
    const bool bullet=route!=D6X_ROUTE_2,fixed=route!=D6X_ROUTE_1;
    const bool angular=test==Torque,ring=test==Force || angular;
    path=si?(fixed?"3A":"1"):(bullet?"3B":"2");
    kind=angular?"torque":test==Offset?"offset":test==Mask?"masked":"force";
    stage="create";
    Case f;
    auto& sim=f.sim;
    sim.setTgsIterations(8,8);sim.setTgsNativeFloatArithmetic(false);
    sim.getSolverInfo().m_numIterations=16;
    btRigidBody b(1,nullptr,&f.shape,one),c(1,nullptr,&f.shape,one),d(1,nullptr,&f.shape,one);
    for(auto* body:{&b,&c,&d}){
        body->setFlags(0);body->setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(body,1,0);
    }
    H second=0;OK(sim.track(b,second));
    f.d.bodies[0]=f.a;f.d.bodies[1]=second;
    f.d.frame_space[0]=D6X_FRAME_COM;
    f.d.backend=si?D6X_PGS:D6X_TGS;
    auto& desc=f.d.desc;
    desc.axis[0].motion=D6_FREE;desc.limits_are_forces=1;
    if(angular){
        desc.angular_config=D6_SWING_TWIST;
        desc.twist={1024,16,4,0,1};desc.angular_target={.6f,0,0,.8f};
    }else{
        desc.axis[0].drive={0,128,4,0,unsigned(test!=Mask)};
        desc.axis[0].target_velocity=16;
        if(test==Offset)desc.frame[0].p.y=desc.frame[1].p.y=.5f;
    }
    f.create();
    const auto id=btTransform::getIdentity();
    btPoint2PointConstraint pin(f.body,c,zero,zero);
    btFixedConstraint lock(f.body,c,id,id);
    btTypedConstraint* native=angular?static_cast<btTypedConstraint*>(&lock):&pin;
    btPhysXFixedConstraint merged(f.body,d,id,id);
    if(bullet)OK(d6::addBulletPGS(sim,*native,true));
    if(fixed)OK(d6::addPhysXTGS(sim,merged,true));
    D6TOptionsV2 o{D6T_ABI_V2,sizeof o,8,8,unsigned(D6T_NATIVE)|D6T_RESTART,0};
    if(route==D6X_ROUTE_3A)o.flags|=D6T_INTERLEAVED;
    D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,D6C_SNAPSHOT|D6C_CACHE,0};
    OK(cache.configure(f.w,f.j,&opt,sizeof opt));
    auto advance=[&](D6XStepV2 tick){
        return si?phases.step(f.w,&o,sizeof o,&tick,sizeof tick):h.step(f.w,&tick,sizeof tick);
    };
    D6LSampleV2 rows[4]{};
    auto count=[&](){
        uint32_t n=999;
        OK(life.history(f.w,f.j,nullptr,sizeof(*rows),0,&n));return n;
    };
    auto read=[&](unsigned n,unsigned first){
        CHECK(count()==n);
        uint32_t used=0;
        OK(life.history(f.w,f.j,rows,sizeof(*rows),4,&used));CHECK(used==n);
        for(unsigned i=0;i<n;++i)CHECK(rows[i].sequence==first+i);
    };
    CHECK(count()==0);
    CHECK(life.capacity(f.w,f.j,65537)==D6_CAPACITY);
    OK(life.capacity(f.w,f.j,4));
    // Strict > break thresholds. The offset case has 2 Nm at the COM,
    // but essentially zero moment about the joint origin.
    OK(h.thresholds(f.w,f.j,angular?.001:test==Mask?.001:4,angular?4:.001));
    auto run=[&](const char* name,unsigned n,double dt,unsigned retained,unsigned last,bool snap){
        stage=name;
        D6XStepV2 tick=step;tick.dt=dt;tick.substeps=n;
        const auto v0=b.getLinearVelocity(),w0=b.getAngularVelocity();
        D6XJointInfoV2 before{},info{};
        OK(h.info(f.w,f.j,&before,sizeof before));
        OK(advance(tick));
        OK(h.info(f.w,f.j,&info,sizeof info));
        CHECK(info.completed==last && bool(info.broken)==snap && bool(info.feedback_valid)==!snap);
        read(retained,last-retained+1);
        CHECK(retained>=n);
        for(unsigned i=retained-n;i<retained;++i){
            const auto& s=rows[i];
            CHECK(s.backend==f.d.backend && s.revision==before.revision && bool(s.broken)==snap);
            CHECK(s.dt==dt);
            std::fprintf(out,"%s,%s,%s,%llu,%llu,%d,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g\n",
                path,kind,stage,(unsigned long long)s.sequence,(unsigned long long)s.revision,int(s.broken),
                s.dt,s.force[0][0],s.force[1][0],s.torque[0][0],s.torque[1][0],s.torque[0][2],s.torque[1][2],
                s.host_linear_impulse[0],s.host_angular_impulse[0],s.host_angular_impulse[2],
                double(angular?b.getAngularVelocity().x()-w0.x():b.getLinearVelocity().x()-v0.x()));
            for(int axis=0;axis<3;++axis){
                for(int side=0;side<2;++side){
                    const double drive=side?4.:-4.;
                    const double force=axis==0 && !angular && test!=Mask?drive:0.;
                    const double torque=axis==0 && angular?drive:axis==2 && test==Offset?-.5*drive:0.;
                    near(s.force[side][axis],force);near(s.torque[side][axis],torque);
                    near(s.linear_impulse[side][axis],force*dt);
                    near(s.angular_impulse[side][axis],torque*dt);
                    if(!snap && i+1==retained){
                        near(info.force[side][axis],force);near(info.torque[side][axis],torque);
                    }
                }
                near(s.host_linear_impulse[axis],s.linear_impulse[0][axis]);
                near(s.host_angular_impulse[axis],angular?s.angular_impulse[0][axis]:0.);
            }
            ++records;
        }
        near(angular?b.getAngularVelocity().x()-w0.x():b.getLinearVelocity().x()-v0.x(),4*n*dt);
        if(test==Offset)near(b.getAngularVelocity().z()-w0.z(),-2*dt);
        D6CReportV2 rpt{};
        if(snap){
            CHECK(cache.report(f.w,f.j,&rpt,sizeof rpt)==D6X_NO_SAMPLE);
            ++broken;
        }else{
            OK(cache.report(f.w,f.j,&rpt,sizeof rpt));CHECK(rpt.route==route);
            if(last==7)CHECK(!rpt.had_history && !rpt.nonzero_seed_rows);
        }
        if(si){
            D6TTraceV2 tr{};OK(phases.read(f.w,f.j,&tr,sizeof tr));
            CHECK(tr.completed==last && bool(tr.broken)==snap);
            for(int axis=0;axis<3;++axis){
                near(tr.linear_impulse[axis],rows[retained-1].host_linear_impulse[axis]);
                near(tr.angular_impulse[axis],rows[retained-1].host_angular_impulse[axis]);
            }
        }
    };
    if(ring){
        // Test strict equality on the exact initial axis. Once rotating,
        // the source quaternion Jacobian need not have exactly unit length.
        if(angular){
            run("equal",1,step.dt,1,1,false);
            OK(h.thresholds(f.w,f.j,.001,5));
            run("rotating",3,step.dt,4,4,false);
        }else run("equal",4,step.dt,4,4,false);
        stage="reject";
        D6LSampleV2 untouched[3]{};untouched[0].sequence=1234;
        uint32_t wanted=0;
        CHECK(life.history(f.w,f.j,untouched,sizeof(*rows),3,&wanted)==D6_CAPACITY);
        CHECK(wanted==4 && untouched[0].sequence==1234 && !untouched[1].sequence && !untouched[2].sequence);
        CHECK(life.history(f.w,f.j,untouched,sizeof(*rows)-1,3,&wanted)!=D6_OK);
        CHECK(h.thresholds(f.w,f.j,-1,0)!=D6_OK);
        D6XStepV2 invalid=step;invalid.substeps=0;CHECK(advance(invalid)!=D6_OK);
        read(4,1);
        OK(life.capacity(f.w,f.j,2));read(2,3);
        run("wrap",1,1./64,2,5,false);++wraps;
        OK(h.thresholds(f.w,f.j,angular?1e6:2,angular?2:1e6));
        run("break",1,step.dt,2,6,true);
        CHECK(h.control(f.w,f.j,D6X_ENABLE)==D6_BUSY);
        OK(h.control(f.w,f.j,D6X_REPAIR));
        OK(h.thresholds(f.w,f.j,1e6,1e6));OK(h.control(f.w,f.j,D6X_ENABLE));
        read(2,5);CHECK(rows[1].broken);
        run("repair",1,step.dt,2,7,false);
        CHECK(rows[0].broken && !rows[1].broken && rows[0].revision<rows[1].revision);
        ++repaired;
    }else{
        run("single",1,step.dt,1,1,false);
        if(test==Offset)++offcentre;else ++hidden;
    }
    stage="release";
    OK(life.capacity(f.w,f.j,0));CHECK(count()==0);
    OK(advance(step));CHECK(count()==0);
    if(fixed)sim.removeConstraint(&merged);
    if(bullet)sim.removeConstraint(native);
    OK(h.destroy(f.w,f.j));CHECK(life.capacity(f.w,f.j,1)==D6X_STALE);
    uint32_t stale=0;CHECK(life.history(f.w,f.j,nullptr,sizeof(*rows),0,&stale)==D6X_STALE);
    OK(sim.untrack(second));OK(sim.untrack(f.a));
    for(auto* body:{&b,&c,&d,&f.body})sim.removeRigidBody(body);
    OK(sim.unbind());++worlds;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"route,test,stage,sequence,revision,broken,dt,fx_a,fx_b,tx_a,tx_b,tz_a,tz_b,host_px,host_lx,host_lz,block_dv_or_dw\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    OK(d6l_query(D6L_ABI_V2,sizeof life,&life));
    for(unsigned route:{D6X_ROUTE_1,D6X_ROUTE_3A,D6X_ROUTE_2,D6X_ROUTE_3B})
        for(auto test:{Force,Torque,Offset,Mask})checkRoute(route,test);
    CHECK(worlds==16 && records==64 && wraps==8 && broken==8 && repaired==8 && hidden==4 && offcentre==4);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("LIFE FEEDBACK PASS worlds=%u records=%u wraps=%u breaks=%u repairs=%u masks=%u offsets=%u\n",
        worlds,records,wraps,broken,repaired,hidden,offcentre);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"feedback %s %s %s rows=%u %s\n",path,kind,stage,records,e.what());return 1;
}
