// External SDK consumer. Sampling is read-only. No calls to select() or seed().
#include <d6z/host.h>
#include <d6order/scope.hpp>
#include <cstdlib>
#include <optional>
#include <d6space/origin.hpp>
#include <d6i/host.h>
#include <d6x/host.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include <algorithm>
#include <array>
#include <vector>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <stdexcept>
#include <string>
namespace {
using H=D6XHandle;
static_assert(sizeof(btScalar)==8,"require Host_double");
D6XApiV2 api{};D6XHostV2 host{};D6JHostV2 rows{};D6CHostV2 cache{};D6WHostV2 warm{};
D6VHostV2 motion{};D6ZHostV2 spatial{};
H session=0;
int id=0,stepNo=0,route,policy,mathMode,control,offset,reverseMode,shapeMode,negative=0;
FILE *table=nullptr,*details=nullptr;
const double dt=1./128;
constexpr int P=4,V=2,N=P+V;
const btVector3 zero(0,0,0),one(1,1,1);
const auto eye=btTransform::getIdentity();
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" " #x);}while(0)
#define OK(x) do{const auto rc_=(x);if(rc_!=D6_OK)throw std::runtime_error(std::to_string(__LINE__)+" " #x " rc="+std::to_string(rc_));}while(0)
bool isPGS(){return route==1||route==3;}
bool bullet(){return route!=2;}
bool physx(){return route!=1;}
bool cross(){return route>=3;}
bool precise(){return isPGS() && policy!=D6J_SOURCE32 && control%2;}
bool restart(){return isPGS() && (control==2 || control==3);}
bool apply(){return control>=2;}
struct Event{
    btSolverEvent e;
    unsigned mask=0;
    std::array<double,3> j{},v{},body{};
};
struct Watch final:btSolverHooks{
    const btTypedConstraint *external,*point,*fixed;
    std::vector<Event> events;
    int prepared[3]{},written[3]{};
    unsigned first[2]{};
    std::vector<const btTypedConstraint*> registry;
    btDiscreteDynamicsWorld* sim=nullptr;
    btSolverRowKey identify(const btTypedConstraint& joint,int n)override{
        unsigned owner=&joint==external?1u:&joint==point?2u:&joint==fixed?3u:0u;
        return {owner,unsigned(n+1)};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b)override{
        if(e.kind!=BT_HOOK_PREPARED && e.kind!=BT_HOOK_BEFORE && e.kind!=BT_HOOK_AFTER && e.kind!=BT_HOOK_WRITEBACK)return true;
        if(!b.size())return true;
        const bool si=e.backend==BT_HOOK_SI;
        CHECK(e.dt==dt && (si || e.backend==BT_HOOK_TGS));
        if(!si)CHECK(e.nativeFloat==bool(mathMode));
        Event v{};v.e=e;
        for(int i=0;i<b.size();++i){
            btSolverRowSample r;
            CHECK(b.read(i,r) && r.key.owner>=1 && r.key.owner<=3);
            unsigned o=unsigned(r.key.owner)-1;
            if(i==0 && e.kind==BT_HOOK_BEFORE){
                CHECK(sim && sim->getNumConstraints()==int(registry.size()));
                for(int k=0;k<int(registry.size());++k)CHECK(registry[k]==sim->getConstraint(k));
                if(!first[!si])first[!si]=o+1;
            }
            CHECK((o==0?isPGS():o==1)==si);
            CHECK((o!=1 || bullet()) && (o!=2 || physx()));
            CHECK(r.source>=0 && r.source<(o==0?1:o==1?3:6) && r.key.row==unsigned(1+r.source));
            CHECK(std::isfinite(double(r.impulse)) && r.lower<=r.impulse && r.impulse<=r.upper);
            unsigned bit=1u<<((o==0?0:o==1?1:4)+r.source);
            if(r.source)CHECK(r.impulse==0);
            if(!o && shapeMode)CHECK(r.upper==8*dt && r.lower==-8*dt);
            CHECK(!(v.mask&bit));v.mask|=bit;
            if(e.kind==BT_HOOK_PREPARED)++prepared[o];
            if(e.kind==BT_HOOK_WRITEBACK)++written[o];
            if(!r.source){
                v.j[o]=r.impulse;
                v.v[o]=r.velocity[o==0?1:0].x();
                v.body[o]=r.velocity[1].x();
            }
        }
        const unsigned expect=si?((isPGS()?1u:0u)|(bullet()?14u:0u)):
            ((!isPGS()?1u:0u)|(physx()?1008u:0u));
        CHECK(v.mask==expect);
        if(e.kind==BT_HOOK_BEFORE || e.kind==BT_HOOK_AFTER){
            CHECK(e.interleaved==(cross() || !si));
            events.push_back(v);
        }
        return true;
    }
};
struct Driver{
    H w;
    D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,dt};
    D6TOptionsV2 opt{D6T_ABI_V2,sizeof opt,P,V,0,0};
    int rc=-1;
    static int run(void* param){
        auto& x=*static_cast<Driver*>(param);
        x.rc=!isPGS()?host.step(x.w,&x.tick,sizeof x.tick):
            precise()?spatial.step(x.w,&x.opt,sizeof x.opt,&x.tick,sizeof x.tick,D6Z_RELATIVE64):
            motion.step(x.w,&x.opt,sizeof x.opt,&x.tick,sizeof x.tick);
        return x.rc==D6_OK?1:-1;
    }
};
struct Metrics{
    int si=0,tgs=0,exchanges=0;
    double momentum=0,exchange=0,writeback=0,seed=0;
};
void peak(double& v,double diff){
    CHECK(std::isfinite(diff));v=std::max(v,std::abs(diff));
}
void verify(const Watch& h,Metrics& m,double first,double restartSeed,const double* before,const double* after,
            const double* fb,double positionEnd,const double* beginX,const double* endX){
    const int counts[3]={1,bullet()?3:0,physx()?6:0};
    for(int o=0;o<3;++o)CHECK(h.prepared[o]==counts[o] && h.written[o]==counts[o]);
    size_t cursor=0;
    double lambda[3]={first,0,0}, x[]={beginX[0],beginX[1],beginX[2]};
    auto vel=[&](int k){return k==0?before[0]-lambda[0]+lambda[1]+lambda[2]:before[k]-lambda[k];};
    int previous=0;double shared=0;
    for(int it=0;it<N;++it){
        // The full SI group restarts in mode 1. In 3A only D6 restarts.
        if(it==P && restart()){
            lambda[0]=restartSeed;
            if(route==1)lambda[1]=0;
        }
        for(int backend:{BT_HOOK_SI,BT_HOOK_TGS}){
            bool si=backend==BT_HOOK_SI;
            if((si&&!bullet())||(!si&&!physx()))continue;
            const int owner=si?1:2;
            for(int j=0;j<2;++j){
                CHECK(cursor<h.events.size());
                const auto& z=h.events[cursor++];const auto& e=z.e;
                CHECK(e.backend==backend && e.iteration==(route==1 && it>=P?it-P:it) && e.kind==(j?BT_HOOK_AFTER:BT_HOOK_BEFORE));
                CHECK(e.phase==(it<P?BT_HOOK_POSITION:BT_HOOK_VELOCITY));
                if(!j && previous && previous!=backend){
                    if(!(restart() && si && it==P)){peak(m.exchange,z.v[owner]-shared);++m.exchanges;}
                }
                if(!j && !it && isPGS()==si)peak(m.seed,z.j[0]-first);
                if(!j && it==P && si && restart())peak(m.seed,z.j[0]-restartSeed);
                for(int k=0;k<3;++k)if((k==0?isPGS():k==1)==si && counts[k]){
                    if(j)lambda[k]=z.j[k];
                    else peak(m.momentum,z.j[k]-lambda[k]);
                }
                for(int k=0;k<3;++k)if((k==0?isPGS():k==1)==si && counts[k]){
                    peak(m.momentum,z.v[k]-vel(0));
                    if(k)peak(m.momentum,z.body[k]-vel(k));
                }
                std::fprintf(details,"%d,%d,%d,%d,%d,%d,%d,%d,%u,%d,%d,%.17g,%.17g,%.17g,%.17g\n",
                     id,stepNo,route,e.backend,it,e.iteration,int(e.interleaved),e.phase,z.mask,j,int(e.nativeFloat),z.v[owner],lambda[0],lambda[1],lambda[2]);
                if(j){shared=z.v[owner];previous=backend;}
            }
            if(si)++m.si;else ++m.tgs;
            // A,C have TGS state. B is SI-only and advances in host precision.
            if(!si && it<P)for(int k=0;k<3;++k){
                if(mathMode && k!=1)x[k]=double(float(x[k])+float(vel(k))*float(dt/P));
                else x[k]+=vel(k)*(dt/P);
            }
            if(si && !physx() && it==P-1){
                for(int k=0;k<3;++k)x[k]+=vel(k)*dt;
            }
            if(si && isPGS() && it==P-1)peak(m.momentum,lambda[0]-positionEnd);
        }
    }
    CHECK(cursor==h.events.size());
    for(int k=0;k<3;++k)if(counts[k]){
        peak(m.momentum,after[k]-vel(k));peak(m.momentum,fb[k]+lambda[k]);
        peak(m.writeback,endX[k]-x[k]);
    }
    CHECK(!cross() || m.exchanges==2*N-1-int(restart()));
    const double eps=mathMode||policy==D6J_SOURCE32?2.e-5:2.e-10;
    if(m.momentum>eps || m.exchange>eps || m.seed>eps || m.writeback>eps)
        std::fprintf(stderr,"reconstruction m=%.10g exchange=%.10g seed=%.10g x=%.10g\n",m.momentum,m.exchange,m.seed,m.writeback);
    CHECK(m.momentum<=eps && m.exchange<=eps && m.seed<=eps && m.writeback<=eps);
}

double tx(){return double(offset)*512.;}
double ty(){return double(offset)*-320.;}
double tz(){return double(offset)*192.;}
struct World {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatch{&config};
    btDbvtBroadphase broad;
    btSphereShape shape{.1};
    btRigidBody a{1,nullptr,&shape,one},b{1,nullptr,&shape,one},c{1,nullptr,&shape,one};
    btRigidBody* body[3]={&a,&b,&c};
    btPoint2PointConstraint point{a,b,zero,zero};
    btPhysXFixedConstraint fixed{a,c,eye,eye};
    btJointFeedback fb{};
    d6x::World sim{&dispatch,&broad,&config};
    H w=0,ha=0,j=0;
    btTypedConstraint* owner=nullptr;
    bool hasB=false,hasT=false;
    D6XJointV2 d{};
    std::optional<d6space::Origin> coordinates;
    World(bool drive=true){
        OK(sim.bind(w));sim.setGravity(zero);
        sim.setTgsIterations(P,V);sim.setTgsNativeFloatArithmetic(mathMode);
        auto& si=sim.getSolverInfo();si.m_numIterations=N;si.m_solverMode=0;si.m_splitImpulse=false;
        si.m_leastSquaresResidualThreshold=-1;
        for(auto* p:body){
            auto tr=eye;tr.setOrigin(btVector3(tx()+.125,ty()-.375,tz()+.625));
            p->setCenterOfMassTransform(tr);p->setInterpolationWorldTransform(tr);
            if(!coordinates)coordinates.emplace(d6space::Point{tx(),ty(),tz()});
            coordinates->importBody(*p);
            CHECK(coordinates->worldTransform(p->getCenterOfMassTransform())==tr);
            CHECK(coordinates->worldTransform(p->getInterpolationWorldTransform())==tr);
            p->setFlags(0);p->setActivationState(DISABLE_DEACTIVATION);sim.addRigidBody(p,1,0);
        }
        OK(sim.track(a,ha));
        point.enableFeedback(true);point.setJointFeedback(&fb);
        D6InputV1 input{};OK(api.defaults(session,&input,sizeof input));
        d.version=D6X_ABI_V2;d.size=sizeof d;d.id=3501;d.backend=isPGS()?D6X_PGS:D6X_TGS;
        d.bodies[1]=ha;d.frame_space[0]=D6X_FRAME_WORLD;d.frame_space[1]=D6X_FRAME_COM;
        d.actor_in_com[0]=d.actor_in_com[1]=d6::identityPose();
        d.desc=input.desc;
        d.desc.frame[0].p.x=float(tx()+.125+(drive?1./65536:0));
        d.desc.limits_are_forces=1;d.desc.preprocessing=D6_PRE_LEGACY;
        auto& x=d.desc.axis[0];x.drive={48,16,shapeMode?8.f:256.f,0,1};
        x.target_velocity=drive?(shapeMode?8.f:1.f):0.f;
        const auto& origin=*coordinates;
        const auto raw=d;
        d6space::Anchors exact{};
        const double gap=drive ? 1./65536 : 0.;
        exact[0]=d6space::Point{tx()+.125+gap,ty()-.375,tz()+.625};
        d=origin.joint(raw,exact);
        const auto back=origin.worldAnchor(d,0);
        CHECK(back.x==exact[0]->x && back.y==exact[0]->y && back.z==exact[0]->z);
        CHECK(d.desc.frame[0].p.x==.125+gap && a.getCenterOfMassPosition().x()==.125);
        if(offset && drive)CHECK(float(back.x)==float(tx()+.125));
        CHECK(!std::memcmp(&raw.desc.frame[1],&d.desc.frame[1],sizeof(D6Pose)));
        if(reverseMode)neighbours();
        OK(rows.create(session,w,&d,sizeof d,0,policy,&j));
        owner=sim.getConstraint(sim.getNumConstraints()-1);
        if(!reverseMode)neighbours();
        D6COptionsV2 options{D6C_ABI_V2,sizeof options,apply()?7u:3u,D6_REUSE_ALLOW_MOVING};
        OK(warm.configure(w,j,&options,sizeof options));
    }
    void neighbours(){
        if(bullet()!=hasB){
            if(hasB)sim.removeConstraint(&point);else OK(d6::addBulletPGS(sim,point,true));
            hasB=bullet();
        }
        if(physx()!=hasT){
            if(hasT)sim.removeConstraint(&fixed);else OK(d6::addPhysXTGS(sim,fixed,true));
            hasT=physx();
        }
    }
    void select(){
        unsigned next=isPGS()?D6X_PGS:D6X_TGS;
        if(next!=d.backend){OK(host.reroute(w,j,next));d.backend=next;}
        neighbours();
    }
    void close(){
        if(hasB)sim.removeConstraint(&point);
        if(hasT)sim.removeConstraint(&fixed);
        OK(host.destroy(w,j));OK(sim.untrack(ha));
        for(auto* p:body)sim.removeRigidBody(p);
        OK(sim.unbind());
    }
};
using Log=std::vector<double>;
Log run(bool watch,bool switching=false,bool idle=false){
    if(switching)route=1;
    World f(!idle);auto& sim=f.sim;
    Log values;
    double lastP=0,lastV=0;
    constexpr int routeSeq[]={1,3,4,2,4,3,1};
    int length=switching?21:12;
    for(stepNo=1;stepNo<=length;++stepNo){
        const bool changed=switching && stepNo>1 && stepNo%3==1;
        if(changed){route=routeSeq[(stepNo-1)/3];f.select();}
        CHECK(sim.getConstraintBackend(f.owner)==(isPGS()?BT_CONSTRAINT_BACKEND_BULLET:BT_CONSTRAINT_BACKEND_PHYSX_TGS));
        if(bullet())CHECK(sim.getConstraintBackend(&f.point)==BT_CONSTRAINT_BACKEND_BULLET);
        if(physx())CHECK(sim.getConstraintBackend(&f.fixed)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
        Driver call{f.w};auto& o=call.opt;
        o.flags=D6T_NATIVE;
        if(route==3)o.flags|=D6T_INTERLEAVED;
        if(apply())o.flags|=D6T_WARM;
        if(restart())o.flags|=D6T_RESTART;
        D6XJointInfoV2 start{};OK(host.info(f.w,f.j,&start,sizeof start));
        if(stepNo==1 && isPGS() && watch){
            const auto state=f.a.getCenterOfMassTransform();
            CHECK(spatial.step(f.w,&o,sizeof o,&call.tick,sizeof call.tick,D6Z_GRID32)==D6_UNSUPPORTED);
            D6XJointInfoV2 guard{};OK(host.info(f.w,f.j,&guard,sizeof guard));
            CHECK(guard.completed==0 && !guard.prepare_calls && f.a.getCenterOfMassTransform()==state);
            ++negative;
        }
        double x0[3],v0[3],x1[3],v1[3];
        const int sign=((stepNo-1)/3)%2?-1:1;
        const double force[3]={1.25,-2.5,3.75};
        for(int k=0;k<3;++k){
            auto& body=*f.body[k];x0[k]=body.getCenterOfMassPosition().x();
            double F=(idle || stepNo==1 || (k==1&&!bullet()) || (k==2&&!physx()))?0:sign*force[k];
            v0[k]=body.getLinearVelocity().x()+F*dt;
            body.applyCentralForce(btVector3(F,0,0));
        }
        Watch obs;obs.external=f.owner;obs.point=&f.point;obs.fixed=&f.fixed;
        std::vector<d6order::Key> keys;
        obs.sim=&sim;
        int sequence=0;
        for(int k=0;k<sim.getNumConstraints();++k){
            auto* ptr=sim.getConstraint(k);
            unsigned tag=(ptr==f.owner?1u:ptr==&f.point?2u:ptr==&f.fixed?3u:0u);
            CHECK(tag);
            sequence=10*sequence+int(tag);
            keys.push_back({ptr,tag});
            obs.registry.push_back(ptr);
        }
        if(!switching || stepNo==1){
            CHECK(sim.getConstraint(reverseMode ? sim.getNumConstraints()-1 : 0)==f.owner);
            if(watch)CHECK(sim.getNumConstraints()>1);
        }
        std::optional<d6order::Scope> order;
        if(!std::getenv("D6_ORDER_OFF"))order.emplace(sim,keys);
        const int steps=watch?btRunWithSolverHooks(sim,obs,Driver::run,&call):Driver::run(&call);
        OK(call.rc);CHECK(steps==1 && sim.getTgsStatus().isOk());
        CHECK(sim.getNumConstraints()==int(obs.registry.size()));
        for(int k=0;k<sim.getNumConstraints();++k)CHECK(sim.getConstraint(k)==obs.registry[k]);
        if(order){
            auto& a=order->counts;
            CHECK(!a.stale && (physx()?a.mixed==1:a.discrete==1));
            if(watch)std::printf("registry,%d,%d,%d,%d,%d,%u,%u,%llu,%llu,%llu\n",id,stepNo,route,reverseMode,sequence,
                obs.first[0],obs.first[1],(unsigned long long)a.islands,(unsigned long long)a.discrete,(unsigned long long)a.mixed);
        }
        CHECK(!sim.getBulletPreparedContactRowCount() && !sim.getContactRouting().getSceneFallbackPairCount());
        CHECK(sim.getTgsPreparedRowCount()==(physx()?6+int(!isPGS()):0));
        if(physx())CHECK(sim.getBulletPreparedJointRowCount()==3*int(bullet())+int(isPGS()));
        CHECK(sim.getInterleavedIterationCount()==(cross()?N:0));
        CHECK(sim.getSolverInfo().m_numIterations==N);
        D6XJointInfoV2 info{};OK(host.info(f.w,f.j,&info,sizeof info));
        CHECK(info.completed==unsigned(stepNo) && info.prepare_calls==start.prepare_calls+1);
        CHECK(info.feedback_valid && !info.broken && info.backend==f.d.backend);
        D6CReportV2 r{};OK(cache.report(f.w,f.j,&r,sizeof r));
        D6WTraceV2 t{};OK(warm.read(f.w,f.j,&t,sizeof t));
        CHECK(t.policy==unsigned(policy) && t.count==1 && t.source_count==1);
        CHECK(t.cache_bytes==(policy==D6J_SOURCE32?4u:8u) && r.route==unsigned(route) && r.backend==info.backend);
        CHECK(t.capture==D6_REUSE_READY && r.capture==t.capture && t.admission==r.admission);
        if(!isPGS())CHECK(r.native_float==unsigned(mathMode));
        const bool hot=apply() && stepNo>1 && !changed;
        CHECK(t.position_seed_rows==unsigned(hot) && t.velocity_seed_rows==unsigned(hot&&restart()));
        CHECK(r.position_seed_rows==t.position_seed_rows && r.velocity_seed_rows==t.velocity_seed_rows);
        if(changed)CHECK(t.admission!=D6_REUSE_READY);
        const double sp=t.seed[0][0],sv=t.seed[1][0],p=t.active[1][0],v=t.active[2][0];
        if(!hot)CHECK(sp==0 && sv==0);
        if(hot){
            double ref=lastP;
            if(!isPGS() && mathMode)ref=float(ref);
            CHECK(sp==ref && sv==(restart()?lastV:0.));
        }
        lastP=p;lastV=v;
        D6VTraceV2 m{};D6ZInfoV2 z{};
        if(isPGS()){
            OK(motion.read(f.w,f.j,&m,sizeof m));const auto& q=m.paired.phase;
            CHECK(q.count==1 && q.completed==info.completed && q.position_iterations==P && q.velocity_iterations==V);
            CHECK(q.rows[0].position_initial==sp && q.rows[0].velocity_initial==(restart()?sv:q.rows[0].position_total));
            CHECK(q.rows[0].position_total==p && q.rows[0].velocity_total==v);
            if(precise()){OK(spatial.read(f.w,f.j,&z,sizeof z));CHECK(z.mode==D6Z_RELATIVE64 && z.completed==q.completed);}
            else CHECK(spatial.read(f.w,f.j,&z,sizeof z)==D6X_NO_SAMPLE);
        }else{
            CHECK(motion.read(f.w,f.j,&m,sizeof m)==D6X_NO_SAMPLE);
            CHECK(spatial.read(f.w,f.j,&z,sizeof z)==D6X_NO_SAMPLE);
        }
        for(int i=0;i<3;++i){
            const auto& body=*f.body[i];
            x1[i]=body.getCenterOfMassPosition().x();v1[i]=body.getLinearVelocity().x();
            CHECK(std::isfinite(x1[i]) && std::isfinite(v1[i]) && body.getAngularVelocity().length2()<1e-16);
            CHECK(body.getLinearVelocity().y()==0 && body.getLinearVelocity().z()==0);
            if(idle)CHECK(x1[i]==x0[i] && v1[i]==0);
            if((i==1&&!bullet()) || (i==2&&!physx()))CHECK(v1[i]==v0[i]);
        }
        const double reactions[]={info.force[1][0]*dt,bullet()?f.fb.m_appliedForceBodyB.x()*dt:0,
            physx()?f.fixed.getPhysXTgsFeedback().m_forceB.x()*dt:0};
        if(!idle && stepNo==1){
            CHECK(std::abs(reactions[0])>1e-4);
            for(int i=1;i<3;++i)if(i==1?bullet():physx())CHECK(std::abs(reactions[i])>1e-4 && std::abs(v1[i])>1e-4);
        }
        Metrics mt;
        if(watch)verify(obs,mt,sp,sv,v0,v1,reactions,p,x0,x1);
        for(int k=0;k<3;++k){
            const auto absolute=f.coordinates->position(*f.body[k]);
            CHECK(absolute.x==tx()+x1[k] && absolute.y==ty()-.375 && absolute.z==tz()+.625);
            x1[k]=absolute.x;
        }
        for(double q:{x1[0],x1[1],x1[2],v1[0],v1[1],v1[2],reactions[0],reactions[1],reactions[2],sp,sv,p,v})values.push_back(q);
        if(watch){
            std::fprintf(table,"%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
                id,stepNo,route,policy,control,mathMode,shapeMode,int(tx()),reverseMode,int(switching),int(idle),
                int(changed),int(t.admission),int(hot),int(restart()),int(precise()),mt.si,mt.tgs,sim.getInterleavedIterationCount(),
                mt.exchanges,obs.prepared[0],obs.prepared[1],obs.prepared[2]);
            for(double q:{x1[0]-tx(),x1[1]-tx(),x1[2]-tx(),v1[0],v1[1],v1[2],reactions[0],reactions[1],reactions[2],sp,sv,p,v,mt.momentum,mt.exchange,mt.writeback,mt.seed})
                std::fprintf(table,",%.17g",q);
            std::fprintf(table,"\n");
        }
    }
    f.close();return values;
}
void test(bool change=false,bool idle=false){
    ++id;auto plain=run(false,change,idle);const auto observed=run(true,change,idle);
    CHECK(plain.size()==observed.size() && std::memcmp(plain.data(),observed.data(),plain.size()*sizeof(double))==0);
}
}
int main(int argc,char** argv)try{
    CHECK(argc==4);table=std::fopen(argv[2],"w");details=std::fopen(argv[3],"w");CHECK(table&&details);
    std::fprintf(table,"id,frame,route,policy,driver,tgs_float,capped,offset,reverse,switching,idle,changed,admission,hot,restart,relative,si_sweeps,tgs_sweeps,overlap,exchanges,external_rows,point_rows,fixed_rows,a,b,c,va,vb,vc,external,point,fixed,seed_p,seed_v,total_p,total_v,momentum_error,exchange_error,write_error,seed_error\n");
    std::fprintf(details,"id,frame,route,backend,iteration,raw_iteration,hook_interleaved,phase,mask,after,native_float,shared,d6,p2p,fixed\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
#define GET(n,x) OK(api.extension(session,D6##n##_EXT_HOST,D6##n##_ABI_V2,sizeof x,&x))
    GET(X,host);GET(J,rows);GET(C,cache);GET(W,warm);GET(V,motion);GET(Z,spatial);
    for(policy=1;policy<=3;++policy)for(route=1;route<=4;++route)
    for(mathMode=0;mathMode<=int(physx());++mathMode)
    for(control=0;control<=5;++control){
        if((control%2) && (policy==1 || !isPGS()))continue;
        if(!isPGS() && control>2)continue;
        for(reverseMode=0;reverseMode<2;++reverseMode)for(shapeMode=0;shapeMode<2;++shapeMode){
            for(int x:{0,2048,-2048}){offset=x;test();}
            offset=0;if(!reverseMode && !shapeMode)test(false,true);
        }
    }
    for(policy=1;policy<=3;++policy)for(mathMode=0;mathMode<2;++mathMode)
    for(control=2;control<=(policy==1?2:3);++control)for(reverseMode=0;reverseMode<2;++reverseMode){
        shapeMode=1;for(int x:{0,2048,-2048}){offset=x;test(true);}
    }
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(table) && !std::ferror(details));CHECK(!std::fclose(table)&&!std::fclose(details));
    std::printf("FOUR PASS pairs=%d negatives=%d\n",id,negative);return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"id=%d step=%d route=%d policy=%d control=%d float=%d offset=%d reverse=%d capped=%d %s\n",
        id,stepNo,route,policy,control,mathMode,offset,reverseMode,shapeMode,e.what());return 1;
}
