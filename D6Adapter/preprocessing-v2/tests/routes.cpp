// Public V2 integration test. Compare independent worlds with observation off/on.
#include <d6x/host.hpp>
#include <d6p/host.h>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::string(#x)+" at "+std::to_string(__LINE__)); } while(0)
#define OK(x) do { D6Status code=(x); if(code!=D6_OK)throw std::runtime_error(std::string(#x)+" status "+std::to_string(code)+" at "+std::to_string(__LINE__)); } while(0)
D6XApiV2 api{};
D6XHostV2 host{};
D6PHostV2 mapping{};
D6XHandle module=0,session=0;
unsigned route,mode,fixture,native,cpu,passed,rejected,reorders,transformed,cross;
FILE* csv=stdout;
const btVector3 zero(0,0,0),ones(1,1,1),load(.25f,-.375f,.5f),pivot(0,.25f,.25f);
const D6XStepV2 step{D6X_ABI_V2,sizeof(D6XStepV2),1,0,1./128};
bool tgs(){return route==D6X_ROUTE_2||route==D6X_ROUTE_3B;}
bool near(double x,double y){return std::abs(x-y)<4e-5*(1+std::abs(y));}
double component(D6Vec3 v,unsigned k){return k==0?v.x:k==1?v.y:v.z;}
void verify(const D6PTraceV2& trace,const D6XJointInfoV2& info) {
    const auto& p=trace.plan;
    const auto& in=trace.input;
    const auto& out=trace.result;
    const unsigned n=p.source.count;
    CHECK(trace.id==info.id && trace.revision==info.revision && trace.completed==info.completed);
    CHECK(trace.backend==info.backend && trace.disabled_host_preprocessing);
    CHECK(trace.sampled && trace.iterations && trace.substep==1);
    if(tgs())CHECK(trace.native_float==native);
    CHECK(p.mode==mode && !p.omitted && n && n<=D6PREP_MAX_ROWS && p.active.count==n);
    CHECK(in.count==n && out.source_count==n && out.active_count==n && !out.omitted_source_mask);
    CHECK(in.phases==out.phases && in.phases && !(in.phases&~7u));
    CHECK(route!=D6X_ROUTE_1 || in.phases==D6P_SINGLE);
    if(route!=D6X_ROUTE_1)CHECK(in.phases==(D6P_POSITION|D6P_VELOCITY));
    const unsigned last=(in.phases&D6P_VELOCITY)?2:(in.phases&D6P_POSITION)?1:0;
    if(fixture==3 && mode>=D6_PRE_ORTHOGONAL) CHECK(!tgs() && out.cross_kind_mask);
    if((fixture==0 && mode>=D6_PRE_ORTHOGONAL)||(fixture==1 && mode==D6_PRE_IMPROVED_SLERP))CHECK(out.mixed_mask);
    transformed+=!!out.mixed_mask;
    cross+=!!out.cross_kind_mask;

    // Independently derive the preprocessing order and the host's second sort.
    unsigned order[D6PREP_MAX_ROWS],slots[D6PREP_MAX_ROWS];
    std::iota(order,order+n,0u);
    std::iota(slots,slots+n,0u);
    if(mode!=D6_PRE_LEGACY)std::stable_sort(order,order+n,[&](unsigned i,unsigned j){
        return p.source.rows[i].solve_hint<p.source.rows[j].solve_hint;
    });
    const auto key=[&](unsigned i){
        const auto& r=p.active.rows[i];
        return (r.flags&D6_ANGULAR)&&r.solve_hint>=2048 ? r.solve_hint-1024 : r.solve_hint;
    };
    if(tgs())std::stable_sort(slots,slots+n,[&](unsigned i,unsigned j){return key(i)<key(j);});
    bool moved=false;
    for(unsigned i=0;i<n;++i){
        CHECK(p.origin[i]==int(order[i]) && p.index[i]==i);
        CHECK(out.sorted_to_source[i]==int(order[i]) && out.sorted_to_active[i]==int(i));
        CHECK(in.backend_to_active[i]==slots[i] && out.backend_to_active[i]==int(slots[i]));
        CHECK(out.active_to_backend[slots[i]]==int(i));
        CHECK(in.total[last][i]==trace.final_total[i]);
        // Anchors agree on both sides at t=0. A projected linear row in
        // these fixtures keeps exactly that common lever arm.
        const auto& r=p.active.rows[slots[i]];
        for(unsigned s=0;s<2;++s)for(unsigned k=0;k<3;++k){
            const double sign=s?-1.:1.;
            CHECK(near(trace.prepared[i][6*s+k],sign*component(s?r.linear1:r.linear0,k)));
            CHECK(near(trace.prepared[i][6*s+3+k],sign*component(s?r.angular1:r.angular0,k)));
        }
        moved|=slots[i]!=i;
    }
    reorders+=moved;
    if(tgs() && fixture==2)CHECK(moved);
    for(unsigned ph=0;ph<3;++ph){
        if(!(in.phases&(1u<<ph)))continue;
        for(unsigned j=0;j<n;++j){
            CHECK(out.active[ph][slots[j]]==float(in.total[ph][j]));
            double sum=0,filtered=0;
            for(unsigned k=0;k<n;++k){
                const unsigned a=slots[k];
                const double contribution=double(p.weights[a][j])*float(in.total[ph][k]);
                sum+=contribution;
                if(p.active.rows[a].flags&D6_OUTPUT_FORCE)filtered+=contribution;
            }
            CHECK(near(out.source[ph][j],sum) && near(out.filtered[ph][j],filtered));
            std::fprintf(csv,"%u,%u,%u,%u,%u,ok,%u,%u,%u,%u,%u,%u,%.12g,%.12g,%.12g,%u,%.9g\n",
                route,mode,fixture,native,cpu,ph,j,slots[j],order[slots[j]],out.mixed_mask,
                out.cross_kind_mask,in.total[ph][j],out.source[ph][order[slots[j]]],out.filtered[ph][order[slots[j]]],
                out.transform_status,out.forward_residual);
        }
    }
    // Reconstruct both endpoint impulses in source coordinates. Cumulative
    // phases overlap, so only the last phase contributes to the feedback.
    for(unsigned side=0;side<2;++side)for(unsigned k=0;k<3;++k){
        double linear=0,angular=0;
        for(unsigned j=0;j<n;++j){
            const auto& row=p.source.rows[j];
            const double impulse=(side?-1.:1.)*out.filtered[last][j];
            linear+=impulse*component(side?row.linear1:row.linear0,k);
            angular+=impulse*component(side?row.angular1:row.angular0,k);
        }
        CHECK(near(linear,info.force[side][k]*step.dt));
        CHECK(near(angular,info.torque[side][k]*step.dt));
    }
}
struct Scene {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    btSphereShape shape{.1f};
    btRigidBody a{1,nullptr,&shape,btVector3(1,3,7)},b{2,nullptr,&shape,btVector3(2,4,6)};
    btRigidBody c{1,nullptr,&shape,ones},d{1,nullptr,&shape,ones};
    btPoint2PointConstraint point{a,c,pivot,pivot};
    btPhysXFixedConstraint fixed{a,d,btTransform::getIdentity(),btTransform::getIdentity()};
    d6x::World sim{&dispatcher,&broad,&cfg};
    D6XHandle w=0,j=0;
    ~Scene(){
        if(j)host.destroy(w,j);
        while(sim.getNumConstraints())sim.removeConstraint(sim.getConstraint(0));
        for(auto* rb:{&a,&b,&c,&d})if(rb->isInWorld())sim.removeRigidBody(rb);
        if(w)sim.unbind();
    }
    std::vector<double> run(bool observe){
        OK(sim.bind(w));
        sim.setGravity(zero);
        sim.setTgsIterations(2,1);
        sim.setTgsNativeFloatArithmetic(native!=0);
        if(cpu){btPhysXCpuSceneSettings o;o.m_enabled=true;CHECK(sim.getContactRouting().setCpuSceneSettings(o).isOk());}
        sim.getSolverInfo().m_numIterations=3;
        sim.getSolverInfo().m_solverMode&=~(SOLVER_USE_WARMSTARTING|SOLVER_RANDMIZE_ORDER);
        for(auto* rb:{&a,&b,&c,&d}){
            if((rb==&c && route==D6X_ROUTE_2)||(rb==&d && route==D6X_ROUTE_1))continue;
            rb->setFlags(0);
            rb->setActivationState(DISABLE_DEACTIVATION);
            sim.addRigidBody(rb,1,0);
        }
        b.setLinearVelocity(load);
        b.setAngularVelocity(btVector3(.375f,-.125f,.125f));
        D6InputV1 x{};OK(api.defaults(session,&x,sizeof x));
        D6XJointV2 q{};
        q.version=D6X_ABI_V2;q.size=sizeof q;q.id=73;
        q.backend=tgs()?D6X_TGS:D6X_PGS;
        OK(sim.track(a,q.bodies[0]));OK(sim.track(b,q.bodies[1]));
        q.frame_space[0]=q.frame_space[1]=D6X_FRAME_COM;
        q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
        q.desc=x.desc;
        auto& v=q.desc;
        v.preprocessing=mode;v.mass_scale={.75f,1.5f,1.25f,.5f};v.limits_are_forces=1;
        if(fixture==1){
            v.angular_config=D6_SLERP;v.slerp={48,4,128,0,1};
            v.angular_target={.2f,.4f,.4f,.8f};v.angular_velocity={.5f,-.25f,.75f};
        }else{
            v.axis[0].motion=v.axis[1].motion=D6_LOCKED;
            if(fixture!=2){
                v.frame[0].p=v.frame[1].p={.5f,.375f,.25f};
                v.axis[2].motion=D6_LIMITED;v.axis[2].lower=-.25f;v.axis[2].upper=.5f;v.axis[2].limit={};
            }
            if(fixture>=2)v.angular_locked=7;
        }
        const auto status=host.create(session,w,&q,sizeof q,&j);
        if(tgs() && fixture==3 && mode>=D6_PRE_ORTHOGONAL){
            CHECK(status==D6_UNSUPPORTED && !j && !sim.getNumConstraints());
            if(observe){++rejected;std::fprintf(csv,"%u,%u,%u,%u,%u,unsupported,,,,,,,,,,,\n",route,mode,fixture,native,cpu);}
            return {};
        }
        OK(status);
        CHECK(sim.getConstraint(0)->getPhysXTgsSettings().m_disablePreprocessing);
        if(route!=D6X_ROUTE_2)OK(d6::addBulletPGS(sim,point,true));
        if(route!=D6X_ROUTE_1)OK(d6::addPhysXTGS(sim,fixed,true));
        D6PTraceV2 trace{};
        if(observe)OK(mapping.step(w,&step,sizeof step,&j,1,&trace,sizeof trace,1));
        else OK(host.step(w,&step,sizeof step));
        D6XJointInfoV2 info{};OK(host.info(w,j,&info,sizeof info));
        CHECK(info.feedback_valid && info.prepare_calls==1 && info.completed==1 && info.backend==q.backend);
        if(observe){
            D6PolicyPlanV1 plan{};OK(host.plan(w,j,&plan,sizeof plan));
            CHECK(!std::memcmp(&plan,&trace.plan,sizeof plan));
            verify(trace,info);++passed;
        }
        // Only the external joint touches B. Neither native constraint receives
        // an initial velocity or direct load on its far body.
        for(unsigned k=0;k<3;++k)CHECK(near((b.getLinearVelocity()[k]-load[k])*2,info.force[1][k]*step.dt*1.25));
        std::vector<double> state;
        for(auto* rb:{&a,&b,&c,&d})if(rb->isInWorld()){
            const auto& pose=rb->getCenterOfMassTransform();
            const auto& linear=rb->getLinearVelocity();
            const auto& angular=rb->getAngularVelocity();
            if(rb==&c||rb==&d)CHECK(linear.length2()+angular.length2()>1e-14);
            for(auto v3:{pose.getOrigin(),pose.getBasis()[0],pose.getBasis()[1],pose.getBasis()[2],linear,angular})
                for(unsigned k=0;k<3;++k)state.push_back(v3[k]);
        }
        return state;
    }
};
}
int main(int argc,char** argv)try{
    CHECK(argc==2||argc==3);
    if(argc==3){csv=std::fopen(argv[2],"w");CHECK(csv);}
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],uint32_t(std::strlen(argv[1])),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6P_EXT_HOST,D6X_ABI_V2,sizeof mapping,&mapping));
    CHECK(mapping.trace_bytes==sizeof(D6PTraceV2) && mapping.scalar_bytes==sizeof(btScalar));
    std::fprintf(csv,"route,mode,fixture,native,cpu,status,phase,slot,active,origin,mixed_mask,cross_kind_mask,total,source_at_origin,filtered_at_origin,transform_status,forward_residual\n");
    for(route=1;route<=4;++route)for(native=0;native<=(route!=1);++native)
    for(cpu=0;cpu<=(route!=1);++cpu)for(mode=0;mode<4;++mode)for(fixture=0;fixture<4;++fixture){
        const auto plain=Scene{}.run(false);
        const auto observed=Scene{}.run(true);
        CHECK(plain==observed);
    }
    CHECK(passed==192&&rejected==16&&reorders&&transformed&&cross);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(csv));if(csv!=stdout)CHECK(!std::fclose(csv));
    std::fprintf(stderr,"routes ok accepted=%u guarded=%u reordered=%u mixed=%u cross=%u\n",passed,rejected,reorders,transformed,cross);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"route=%u mode=%u fixture=%u native=%u cpu=%u: %s\n",route,mode,fixture,native,cpu,e.what());
    return 1;
}
