// Verify the full time-dependent Jacobian, not only the projected basis at t=0.
// Recompute motion and angular response by rotating each raw source arm
// separately. This oracle never reads the extension's compressed arm weights.
#include <d6x/host.hpp>
#include <d6k/host.h>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
#define CHECK(expr) do { if(!(expr)) throw std::runtime_error(std::string(#expr)+" line "+std::to_string(__LINE__)); } while(0)
#define OK(expr) do { auto status=(expr); if(status!=D6_OK) throw std::runtime_error(std::string(#expr)+" status "+std::to_string(status)); } while(0)
using V=btVector3;
using H=D6XHandle;
D6XApiV2 api{};
D6XHostV2 host{};
D6KHostV2 backend{};
H module=0,session=0;
const D6XStepV2 step{D6X_ABI_V2,sizeof(D6XStepV2),1,0,1./64};
const V z(0,0,0),unit(1,1,1);
const btTransform initial(btQuaternion(.2f,.4f,.4f,.8f).normalized(),z);
FILE* csv=nullptr;
unsigned cpu,native,mixed,mode,locks,phaseIndex,rowIndex,scenes,rows,projected;
double maxJ=0,maxBias=0;
V vec(D6Vec3 a){return V(a.x,a.y,a.z);}
V vec(const double* a){return V(btScalar(a[0]),btScalar(a[1]),btScalar(a[2]));}
bool near(double a,double b){return std::abs(a-b)<=3e-5*(1+std::abs(b));}
bool closeVec(const V& a,const V& b){return (a-b).length()<=3e-5*(1+b.length());}

struct Sample {
    btSolverEvent event{};
    btTransform pose[2];
    std::vector<btSolverRowSample> values;
};
struct Probe:btSolverHooks {
    const btTypedConstraint* owner=nullptr;
    std::vector<Sample> samples;
    btSolverRowKey identify(const btTypedConstraint& c,int i) override {
        return &c==owner?btSolverRowKey(73,uint64_t(i)+1):btSolverRowKey();
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b) override {
        if(e.kind!=BT_HOOK_BEFORE && e.kind!=BT_HOOK_AFTER)return true;
        Sample s;
        s.event=e;
        s.pose[0]=owner->getRigidBodyA().getCenterOfMassTransform();
        s.pose[1]=owner->getRigidBodyB().getCenterOfMassTransform();
        for(int j=0;j<b.size();++j){
            btSolverRowSample r;
            if(!b.read(j,r))return false;
            s.values.push_back(r);
        }
        if(!s.values.empty())samples.push_back(s);
        return true;
    }
};

struct Scene {
    btDefaultCollisionConfiguration cfg;
    btCollisionDispatcher dispatcher{&cfg};
    btDbvtBroadphase broad;
    btSphereShape shape{.1f};
    btRigidBody a{1,nullptr,&shape,V(1,3,7)},b{2,nullptr,&shape,V(2,4,6)};
    btRigidBody c{1,nullptr,&shape,unit},d{1,nullptr,&shape,unit};
    btPoint2PointConstraint point{a,c,z,z};
    btPhysXFixedConstraint fixed{c,d,btTransform::getIdentity(),btTransform::getIdentity()};
    d6x::World sim{&dispatcher,&broad,&cfg};
    H w=0,j=0;
    ~Scene(){
        if(j)host.destroy(w,j);
        while(sim.getNumConstraints())sim.removeConstraint(sim.getConstraint(0));
        for(auto* rb:{&a,&b,&c,&d})if(rb->isInWorld())sim.removeRigidBody(rb);
        if(w)sim.unbind();
    }
    void create(){
        OK(sim.bind(w));
        sim.setGravity(z);
        sim.setTgsIterations(4,1);
        sim.setTgsNativeFloatArithmetic(native!=0);
        if(cpu){btPhysXCpuSceneSettings o;o.m_enabled=true;CHECK(sim.getContactRouting().setCpuSceneSettings(o).isOk());}
        auto& info=sim.getSolverInfo();
        info.m_numIterations=5;
        info.m_solverMode&=~(SOLVER_RANDMIZE_ORDER|SOLVER_USE_WARMSTARTING);
        info.m_leastSquaresResidualThreshold=-1;
        for(auto* rb:{&a,&b,&c,&d}){
            if(!mixed && (rb==&c||rb==&d))continue;
            rb->setCenterOfMassTransform(initial);
            rb->setFlags(0);
            rb->setActivationState(DISABLE_DEACTIVATION);
            sim.addRigidBody(rb,1,0);
        }
        a.setAngularVelocity(V(2.25f,-1.125f,1.75f));
        b.setAngularVelocity(V(-.75f,1.75f,.875f));
        b.setLinearVelocity(V(.375f,-.625f,.1875f));
        D6InputV1 x{};
        OK(api.defaults(session,&x,sizeof x));
        D6XJointV2 q{};
        q.version=D6X_ABI_V2;q.size=sizeof q;q.id=73;q.backend=D6X_TGS;
        q.frame_space[0]=q.frame_space[1]=D6X_FRAME_COM;
        q.actor_in_com[0]=q.actor_in_com[1]=d6::identityPose();
        OK(sim.track(a,q.bodies[0]));OK(sim.track(b,q.bodies[1]));
        q.desc=x.desc;
        auto& v=q.desc;
        v.preprocessing=mode;v.mass_scale={.75f,1.5f,1.25f,.5f};
        v.angular_locked=locks;
        v.frame[0].p={.5f,.375f,.25f};
        v.frame[1].p={.5625f,.28125f,.40625f};
        v.axis[0].motion=v.axis[1].motion=D6_LOCKED;
        v.axis[2].motion=D6_LIMITED;v.axis[2].lower=-.25f;v.axis[2].upper=.125f;
        v.axis[2].limit={};
        if(locks==2){v.distance_enabled=1;v.distance=.125f;v.linear_intervals_enabled=0;}
        OK(backend.create(session,w,&q,sizeof q,0,&j));
        if(mixed){OK(d6::addBulletPGS(sim,point,true));OK(d6::addPhysXTGS(sim,fixed,true));}
    }
    std::vector<double> run(D6KTraceV2& t,Probe* probe){
        create();
        if(probe){
            probe->owner=sim.getConstraint(0);
            CHECK(btStepWithSolverHooks(sim,*probe,btScalar(step.dt),1,btScalar(step.dt))==1);
        }else OK(backend.step(w,&step,sizeof step,&j,1,&t,sizeof t,1));
        CHECK(sim.getTgsStatus().isOk());
        D6XJointInfoV2 i{};OK(host.info(w,j,&i,sizeof i));
        CHECK(i.prepare_calls==1 && i.completed==1 && i.feedback_valid);
        const auto& p=t.map.plan;
        V linear[2]={z,z},angular[2]={z,z};
        for(unsigned k=0;k<p.source.count;++k){
            const auto& row=p.source.rows[k];
            const auto impulse=t.map.result.filtered[2][k];
            linear[0]+=vec(row.linear0)*impulse;linear[1]-=vec(row.linear1)*impulse;
            angular[0]+=vec(row.angular0)*impulse;angular[1]-=vec(row.angular1)*impulse;
        }
        for(int side=0;side<2;++side){
            CHECK(closeVec(vec(i.force[side])*step.dt,linear[side]));
            CHECK(closeVec(vec(i.torque[side])*step.dt,angular[side]));
        }
        CHECK(closeVec(vec(i.host_linear_impulse),linear[0]));
        CHECK(closeVec(vec(i.host_angular_impulse),angular[0]-vec(p.source.body0_world_offset).cross(linear[0])));
        if(mixed)CHECK(d.getLinearVelocity().length2()>1e-12);
        std::vector<double> state;
        for(auto* rb:{&a,&b,&c,&d})if(rb->isInWorld()){
            const auto& pose=rb->getCenterOfMassTransform();
            for(const V& v:{pose.getOrigin(),pose.getBasis()[0],pose.getBasis()[1],pose.getBasis()[2],
                            rb->getLinearVelocity(),rb->getAngularVelocity()})
                for(int k=0;k<3;++k)state.push_back(v[k]);
        }
        return state;
    }
};

void verify(const D6KTraceV2& t,const Probe& probe){
    const auto& p=t.map.plan;
    CHECK(t.map.backend==D6X_TGS && t.map.native_float==native && t.map.disabled_host_preprocessing);
    CHECK(t.map.input.phases==(D6P_POSITION|D6P_VELOCITY));
    CHECK(p.mode==mode && p.active.count && !p.omitted);
    if(mode>=D6_PRE_ORTHOGONAL){CHECK(t.map.result.cross_kind_mask);++projected;}
    else CHECK(!t.map.result.cross_kind_mask);
    CHECK(probe.samples.size()==2*t.map.iterations && probe.samples.size()>=6);
    const V cb=vec(p.source.anchor[1]),ca=vec(p.source.anchor[0]);
    const auto& basis=initial.getBasis();
    V shift=z;
    for(int axis=0;axis<2;++axis){
        V e=basis.getColumn(axis);
        shift-=e*e.dot(cb-ca);
    }
    CHECK(shift.length()>.1);
    V theta[2]={z,z};
    unsigned positions=0,velocities=0;
    double excursion=0;
    for(size_t sweep=0;sweep<probe.samples.size();sweep+=2){
        const auto& before=probe.samples[sweep];
        const auto& after=probe.samples[sweep+1];
        CHECK(before.event.kind==BT_HOOK_BEFORE && after.event.kind==BT_HOOK_AFTER);
        CHECK(before.values.size()==p.active.count && after.values.size()==p.active.count);
        phaseIndex=unsigned(before.event.phase);
        CHECK(phaseIndex==BT_HOOK_POSITION || phaseIndex==BT_HOOK_VELOCITY);
        const bool position=phaseIndex==BT_HOOK_POSITION;
        const bool last=sweep+2==probe.samples.size() || probe.samples[sweep+2].event.phase!=int(phaseIndex);
        for(const auto& sample:before.values){
            rowIndex=unsigned(sample.source);
            CHECK(rowIndex<p.active.count);
            const auto& actual=t.rows[rowIndex];
            const auto& active=p.active.rows[rowIndex];
            CHECK(actual.ready && near(actual.dt,step.dt) && actual.h>0 && actual.cfm==0);
            CHECK(near(actual.response*actual.inverse_diagonal,1) && near(actual.kinematic_speed,0));
            CHECK(near(actual.initial_bias,actual.bias_scale*active.geometric_error));
            CHECK(near(actual.velocity_multiplier,-1) && near(actual.target_velocity,0));
            CHECK(closeVec(vec(actual.correction[0]),shift) && closeVec(vec(actual.correction[1]),z));
            double motion=0,err=0;
            for(unsigned side=0;side<2;++side){
                const auto& pose=before.pose[side];
                const auto rotation=pose.getBasis()*basis.transpose();
                V lin=z,ang=z;
                for(unsigned j=0;j<p.source.count;++j){
                    const auto& raw=p.source.rows[j];
                    const btScalar weight=(side?-1:1)*p.weights[rowIndex][j];
                    if(!weight)continue;
                    if(raw.flags&D6_ANGULAR){
                        const V axis=vec(side?raw.angular1:raw.angular0);
                        ang+=weight*axis;
                        motion+=weight*axis.dot(theta[side]);
                    }else{
                        const V axis=vec(side?raw.linear1:raw.linear0);
                        const V arm=cb-initial.getOrigin()+((!side && raw.kind==D6_ROW_LINEAR_LOCK)?shift:z);
                        const V rotated=rotation*arm;
                        ang+=weight*rotated.cross(axis);
                        lin+=weight*axis;
                        motion+=weight*axis.dot(pose.getOrigin()-initial.getOrigin()+rotated-arm);
                    }
                }
                CHECK(closeVec(lin,sample.linear[side]));
                err=std::max(err,double((ang-sample.angular[side]).length()));
                const V original=vec(t.map.prepared[actual.slot]+6*side+3);
                excursion=std::max(excursion,double((original-sample.angular[side]).length()));
                CHECK(closeVec(ang,sample.angular[side]));
                if(last){
                    CHECK(closeVec(vec(actual.jacobian[phaseIndex]+6*side),lin));
                    CHECK(closeVec(vec(actual.jacobian[phaseIndex]+6*side+3),ang));
                }
            }
            CHECK(sample.diagonal>0);
            const double bias=(position || (active.flags&D6_KEEP_BIAS))?
                std::clamp(actual.initial_bias+actual.bias_scale*motion,
                           (active.solve_hint&1)?-1e100:-actual.max_bias,actual.max_bias):0.;
            const double predicted=(bias+actual.target_velocity)*sample.diagonal;
            const double residual=std::abs(sample.rhs-predicted)/(1.+std::abs(predicted)+std::abs(actual.bias_scale*sample.diagonal));
            CHECK(residual<2e-5);
            maxBias=std::max(maxBias,residual);maxJ=std::max(maxJ,err);
            if(!sweep)CHECK(near(actual.position_rhs,sample.rhs));
            if(last){
                CHECK(near(actual.rhs[phaseIndex],sample.rhs));
                CHECK(near(position?actual.last_position_rhs:actual.last_velocity_rhs,sample.rhs));
                CHECK(near(position?actual.position_impulse:actual.velocity_impulse,t.map.input.total[phaseIndex][actual.slot]));
            }
            std::fprintf(csv,"%u,%u,%u,%u,%u,%zu,%u,%u,%u,%.10g,%.10g,%.10g,%.10g\n",
                native,cpu,mixed,mode,locks,sweep/2,phaseIndex,rowIndex,actual.slot,err,predicted,double(sample.rhs),residual);
            ++rows;
        }
        if(position){
            ++positions;
            for(int i=0;i<2;++i)theta[i]+=after.values[0].spin[i]*btScalar(t.rows[0].h);
        }else ++velocities;
    }
    CHECK(positions>=2 && velocities && near(positions*t.rows[0].h,step.dt));
    CHECK(excursion>1e-5);
    for(unsigned i=0;i<p.active.count;++i)
        CHECK(t.rows[i].position_count==positions && t.rows[i].velocity_count==velocities);
    ++scenes;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);
    csv=std::fopen(argv[2],"w");CHECK(csv);
    std::fprintf(csv,"native,cpu,mixed,mode,angular_locks,sweep,phase,active,slot,angular_error,rhs_reference,rhs_solver,normalized_rhs_error\n");
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],uint32_t(std::strlen(argv[1])),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof backend,&backend));
    CHECK(backend.trace_bytes==sizeof(D6KTraceV2) && backend.scalar_bytes==sizeof(btScalar));
    for(native=0;native<2;++native)for(cpu=0;cpu<2;++cpu)for(mixed=0;mixed<2;++mixed)
    for(mode=0;mode<4;++mode)for(unsigned mask:{2u,7u}){
        locks=mask;
        D6KTraceV2 trace{};
        Probe probe;
        const auto recorded=Scene{}.run(trace,nullptr);
        const auto observed=Scene{}.run(trace,&probe);
        CHECK(recorded==observed);
        verify(trace,probe);
    }
    CHECK(scenes==64 && projected==32);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(csv) && !std::fclose(csv));
    std::printf("geometry scenes=%u cross=%u samples=%u max_J=%.9g max_normalized_rhs=%.9g\n",scenes,projected,rows,maxJ,maxBias);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"geometry native=%u cpu=%u mix=%u mode=%u locks=%u phase=%u active=%u: %s\n",
                 native,cpu,mixed,mode,locks,phaseIndex,rowIndex,e.what());
    return 1;
}
