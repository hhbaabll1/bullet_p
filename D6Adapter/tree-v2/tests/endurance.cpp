// Matched V2 closed loop. All edges are real Fixed constraints so even
// pure SI can run the identical geometry and loading. The three centres
// lie on X; axial force and twist then have independent momentum oracles.
#include <d6l/host.h>
#include <BulletDynamics/ConstraintSolver/btFixedConstraint.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include "world_fixture.hpp"
#include <algorithm>
#include <array>
#include <vector>

namespace {
D6LHostV2 life{};
D6THostV2 phases{};
D6CHostV2 cache{};
constexpr unsigned steps=10240,period=512,capacity=17;
constexpr double dt=1./256;
const btVector3 axis(1,0,0),one(1,1,1);
const char* path="";
unsigned frame=0,run=0;
float direction(unsigned n){return (frame/n)%2?-1.f:1.f;}
btTransform local(btScalar x){return btTransform(btQuaternion::getIdentity(),axis*x);}
void peak(double& value,double x,double limit,const char* label){
    if(!std::isfinite(x) || x>limit){
        std::fprintf(stderr,"%s=%.12g limit=%.12g ",label,x,limit);
        CHECK(false);
    }
    value=std::max(value,x);
}

// Across each ring wrap, target change and final partial block, compare
// all samples to independently read per-step joint info, oldest first.
struct History {
    D6XJointInfoV2 past[capacity]{};
    void record(Case& f,const D6XJointInfoV2& info){
        past[frame%capacity]=info;
        if((frame+1)%capacity && frame%period && frame+1<steps)return;
        D6LSampleV2 rows[capacity]{};
        uint32_t n=0;
        OK(life.history(f.w,f.j,rows,sizeof(*rows),capacity,&n));
        CHECK(n==std::min(capacity,frame+1));
        for(unsigned i=0;i<n;++i){
            const unsigned index=frame+1-n+i;
            const auto& s=rows[i];
            const auto& ref=past[index%capacity];
            CHECK(s.sequence==index+1 && s.revision==ref.revision && s.backend==ref.backend);
            CHECK(!s.broken && s.dt==dt);
            for(int j=0;j<3;++j){
                CHECK(s.host_linear_impulse[j]==ref.host_linear_impulse[j]);
                CHECK(s.host_angular_impulse[j]==ref.host_angular_impulse[j]);
                for(int side=0;side<2;++side){
                    CHECK(s.force[side][j]==ref.force[side][j] && s.torque[side][j]==ref.torque[side][j]);
                    CHECK(s.linear_impulse[side][j]==s.force[side][j]*dt);
                    CHECK(s.angular_impulse[side][j]==s.torque[side][j]*dt);
                }
            }
        }
    }
};

// Endpoints (A,B), (A,C), (B,C). Both candidates have identical local
// frames; register only one, and always read its own measured feedback.
struct Edge {
    btJointFeedback fb{};
    btFixedConstraint si;
    btPhysXFixedConstraint tgs;
    bool native;
    Edge(btRigidBody& a,btRigidBody& b,btScalar arm,bool bullet):
        si(a,b,local(arm),local(-arm)),tgs(a,b,local(arm),local(-arm)),native(bullet){
        si.enableFeedback(true);si.setJointFeedback(&fb);
    }
    void add(d6x::World& sim){
        if(native)OK(d6::addBulletPGS(sim,si,true));
        else OK(d6::addPhysXTGS(sim,tgs,true));
    }
    void remove(d6x::World& sim){
        if(native)sim.removeConstraint(&si);else sim.removeConstraint(&tgs);
    }
    btVector3 force(int side)const{
        if(native)return side?fb.m_appliedForceBodyB:fb.m_appliedForceBodyA;
        const auto& f=tgs.getPhysXTgsFeedback();return side?f.m_forceB:f.m_forceA;
    }
    btVector3 torque(int side)const{
        if(native)return side?fb.m_appliedTorqueBodyB:fb.m_appliedTorqueBodyA;
        const auto& f=tgs.getPhysXTgsFeedback();return side?f.m_torqueB:f.m_torqueA;
    }
};
struct Sample {
    // 3*(position, quaternion, v, w) + 4*(force, torque) at both ends.
    std::array<double,87> values{};
    double x=0,twist=0;
};
struct Result {
    std::vector<Sample> trace;
    double gap=0,angle=0,speed=0,spin=0,energy=0,linear=0,angular=0;
    double impulse[4]{},moment[4]{};
};

Result simulate(unsigned route,const Result* previous){
    const bool si=route==D6X_ROUTE_1 || route==D6X_ROUTE_3A;
    const bool mixed=route==D6X_ROUTE_3A || route==D6X_ROUTE_3B;
    Case f;
    auto& sim=f.sim;
    sim.setTgsIterations(8,8);sim.setTgsNativeFloatArithmetic(false);
    sim.getSolverInfo().m_numIterations=16;
    btRigidBody b(1,nullptr,&f.shape,one),c(1,nullptr,&f.shape,one);
    b.setCenterOfMassTransform(local(-.5f));c.setCenterOfMassTransform(local(.5f));
    btRigidBody* bodies[]={&f.body,&b,&c};
    for(auto* body:{&b,&c}){
        body->setFlags(0);body->setActivationState(DISABLE_DEACTIVATION);
        sim.addRigidBody(body,1,0);
    }
    Edge ab(f.body,b,-.25f,route!=D6X_ROUTE_2);
    Edge ac(f.body,c,.25f,route==D6X_ROUTE_1);
    Edge bc(b,c,.5f,route==D6X_ROUTE_1);
    Edge* edges[]={&ab,&ac,&bc};
    f.d.backend=si?D6X_PGS:D6X_TGS;
    auto& d=f.d.desc;
    d.axis[0].motion=D6_FREE;d.axis[1].motion=d.axis[2].motion=D6_LOCKED;
    d.angular_config=D6_SWING_TWIST;d.angular_locked=6;d.limits_are_forces=1;
    d.axis[0].drive={256,48,64,0,1};d.twist={192,48,64,0,1};
    auto target=[&](){
        d.axis[0].target_position=.078125f*direction(period);
        const float x=.0625f*direction(period);
        d.angular_target={x,0,0,std::sqrt(1.f-x*x)};
    };
    frame=0;target();f.create();
    for(auto* e:edges)e->add(sim);
    D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,D6C_SNAPSHOT|D6C_CACHE,0};
    OK(cache.configure(f.w,f.j,&opt,sizeof opt));OK(life.capacity(f.w,f.j,capacity));
    D6TOptionsV2 o{D6T_ABI_V2,sizeof o,8,8,unsigned(D6T_NATIVE)|D6T_RESTART,0};
    if(mixed && si)o.flags|=D6T_INTERLEAVED;
    D6XStepV2 tick=step;tick.dt=dt;
    D6XJointInfoV2 info{};OK(h.info(f.w,f.j,&info,sizeof info));
    auto revision=info.revision;
    History history;
    Result res;
    if(!previous)res.trace.reserve(steps);
    for(frame=0;frame<steps;++frame){
        if(frame && frame%period==0){
            target();OK(h.update(f.w,f.j,&f.d,sizeof f.d));++revision;
            OK(h.info(f.w,f.j,&info,sizeof info));
            CHECK(!info.feedback_valid && info.completed==frame && info.prepare_calls==frame);
        }
        const double load[]={.5*direction(150),2*direction(97),-3*direction(131)};
        const double couple[]={.25*direction(117),1.25*direction(103),-.875*direction(83)};
        btVector3 v0[3],w0[3];
        for(int i=0;i<3;++i){
            v0[i]=bodies[i]->getLinearVelocity();w0[i]=bodies[i]->getAngularVelocity();
            bodies[i]->applyCentralForce(axis*btScalar(load[i]));
            bodies[i]->applyTorque(axis*btScalar(couple[i]));
        }
        if(si)OK(phases.step(f.w,&o,sizeof o,&tick,sizeof tick));
        else OK(h.step(f.w,&tick,sizeof tick));
        OK(h.info(f.w,f.j,&info,sizeof info));
        CHECK(info.completed==frame+1 && info.prepare_calls==info.completed && info.revision==revision);
        CHECK(info.feedback_valid && !info.broken && info.backend==f.d.backend && info.last_status==D6_OK);
        CHECK(sim.getNumConstraints()==4 && !f.dispatcher.getNumManifolds() && sim.getTgsStatus().isOk());
        const int tgsRows=route==D6X_ROUTE_1?0:route==D6X_ROUTE_2?24:si?12:18;
        CHECK(sim.getTgsPreparedRowCount()==tgsRows);
        if(mixed)CHECK(sim.getInterleavedIterationCount()==16 && sim.getBulletPreparedJointRowCount()==24-tgsRows);
        D6CReportV2 report{};OK(cache.report(f.w,f.j,&report,sizeof report));
        CHECK(report.route==route && report.active_count==6);
        if(si){
            D6TTraceV2 tr{};OK(phases.read(f.w,f.j,&tr,sizeof tr));
            CHECK(tr.count==6 && tr.completed==info.completed && tr.position_iterations==8 && tr.velocity_iterations==8);
        }
        history.record(f,info);
        Sample sample;
        unsigned n=0;
        auto save=[&](const btVector3& v){for(int i=0;i<3;++i)sample.values[n++]=v[i];};
        btVector3 force[3]={zero,zero,zero},torque[3]={zero,zero,zero};
        constexpr int endpoints[][2]={{-1,0},{0,1},{0,2},{1,2}};
        auto vector=[](const double* x){return btVector3(btScalar(x[0]),btScalar(x[1]),btScalar(x[2]));};
        for(int i=0;i<4;++i){
            for(int side=0;side<2;++side){
                const auto F=i?edges[i-1]->force(side):vector(info.force[side]);
                const auto T=i?edges[i-1]->torque(side):vector(info.torque[side]);
                save(F);save(T);
                const int index=endpoints[i][side];
                if(index>=0){force[index]+=F;torque[index]+=T;}
                if(side){res.impulse[i]+=dt*std::abs(double(F.x()));res.moment[i]+=dt*std::abs(double(T.x()));}
            }
        }
        const auto a=f.body.getCenterOfMassPosition();
        const auto q=f.body.getCenterOfMassTransform().getRotation();
        sample.x=a.x();sample.twist=2*std::atan2(double(q.x()),double(q.w()));
        CHECK(std::abs(sample.x)<.35 && std::abs(sample.twist)<.5);
        if((frame+1)%period==0)CHECK(direction(period)*sample.x>.02 && direction(period)*sample.twist>.04);
        double kinetic=0;
        for(int i=0;i<3;++i){
            const auto& body=*bodies[i];
            const auto p=body.getCenterOfMassPosition(),v=body.getLinearVelocity(),w=body.getAngularVelocity();
            const auto rot=body.getCenterOfMassTransform().getRotation();
            save(p);for(int j=0;j<4;++j)sample.values[n++]=rot[j];save(v);save(w);
            CHECK(std::abs(double(rot.length2())-1)<2e-5 && body.getTotalForce()==zero && body.getTotalTorque()==zero);
            const auto diff=q.inverse()*rot;
            const btVector3 imaginary(diff.x(),diff.y(),diff.z());
            peak(res.angle,2*std::atan2(double(imaginary.length()),std::abs(double(diff.w()))),.02,"twist drift");
            peak(res.gap,(p-a-axis*(i==0?0.f:i==1?-.5f:.5f)).length(),.008,"spacing drift");
            peak(res.speed,v.length(),4,"speed");peak(res.spin,w.length(),5,"spin");
            kinetic+=.5*double(v.length2()+w.length2());
            peak(res.linear,(v-v0[i]-(force[i]+axis*btScalar(load[i]))*btScalar(dt)).length(),2e-4,"linear impulse");
            peak(res.angular,(w-w0[i]-(torque[i]+axis*btScalar(couple[i]))*btScalar(dt)).length(),2e-4,"angular impulse");
        }
        peak(res.energy,kinetic,24,"kinetic energy");
        CHECK(n==sample.values.size());
        for(double x:sample.values)CHECK(std::isfinite(x));
        if(previous)CHECK(previous->trace[frame].values==sample.values);
        else res.trace.push_back(sample);
    }
    for(int i=0;i<4;++i)CHECK(res.impulse[i]>1 && res.moment[i]>.5);
    for(auto* e:edges)e->remove(sim);
    sim.removeRigidBody(&b);sim.removeRigidBody(&c);f.close();
    return res;
}

Result replay(unsigned route,const char* name,const Result* ref){
    path=name;
    run=1;auto a=simulate(route,nullptr);
    run=2;simulate(route,&a);
    double x=0,twist=0;
    if(ref)for(unsigned i=0;i<steps;++i){
        const double dx=a.trace[i].x-ref->trace[i].x,da=a.trace[i].twist-ref->trace[i].twist;
        x+=dx*dx;twist+=da*da;
    }
    x=std::sqrt(x/steps);twist=std::sqrt(twist/steps);
    CHECK(x<=.02 && twist<=.03);
    std::fprintf(out,"%s,%u,2,%u,%u,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g",
        name,steps,steps/period-1,capacity,a.gap,a.angle,a.speed,a.spin,a.energy,a.linear,a.angular,x,twist);
    for(double v:a.impulse)std::fprintf(out,",%.12g",v);
    for(double v:a.moment)std::fprintf(out,",%.12g",v);
    std::fprintf(out,",exact\n");CHECK(!std::fflush(out));
    std::printf("endurance route=%s steps=%u repeats=2 linear=%.9g angular=%.9g rms_x=%.9g rms_twist=%.9g replay=exact\n",
        path,steps,a.linear,a.angular,x,twist);
    return a;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"route,steps,repeats,target_changes,history,gap,angle,speed,spin,energy,linear_error,angular_error,rms_x_vs_2,rms_twist_vs_2,J_D6,J_AB,J_AC,J_BC,L_D6,L_AB,L_AC,L_BC,replay\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    OK(d6l_query(D6L_ABI_V2,sizeof life,&life));
    const auto ref=replay(D6X_ROUTE_2,"2",nullptr);
    replay(D6X_ROUTE_1,"1",&ref);
    replay(D6X_ROUTE_3A,"3A",&ref);
    replay(D6X_ROUTE_3B,"3B",&ref);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("TREE ENDURANCE PASS routes=4 repeats=2 steps_per_run=%u physical_steps=%u history=%u values=87\n",
        steps,8*steps,capacity);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"endurance route=%s repeat=%u step=%u %s\n",path,run,frame+1,e.what());return 1;
}
