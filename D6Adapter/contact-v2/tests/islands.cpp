// Inspect actual native solve groups, not just broadphase overlaps. Each case
// uses one public host step per physical substep, except the cancellation test.
#include <d6f/host.h>
#include <BulletCollision/CollisionDispatch/btSimulationIslandManager.h>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>
#include "world_fixture.hpp"

namespace {
D6THostV2 phases{};
D6CHostV2 cache{};
const btVector3 one(1,1,1),X(1,0,0),Y(0,1,0),Z(0,0,1);
constexpr unsigned contact=unsigned(D6T_NATIVE)|D6T_CONTACTS|D6T_RESTART;
const char* scene="init";
int trial=0;
unsigned records=0,joins=0,splits=0,independent=0,refused=0,retries=0,platforms=0,stacks=0;
void near(double actual,double expected,double tol=3e-5){
    if(!(std::abs(actual-expected)<=tol)){
        std::fprintf(stderr,"actual %.15g expected %.15g\n",actual,expected);
        CHECK(false);
    }
}
void resetBody(btRigidBody& b,const btVector3& p,const btVector3& v){
    auto pose=btTransform::getIdentity();pose.setOrigin(p);
    b.setCenterOfMassTransform(pose);b.setInterpolationWorldTransform(pose);
    b.setLinearVelocity(v);b.setAngularVelocity(zero);b.clearForces();b.activate(true);
}
void add(Case& f,btRigidBody& b,int mask=1){
    b.setFlags(0);b.setActivationState(DISABLE_DEACTIVATION);f.sim.addRigidBody(&b,1,mask);
}
double normal(Case& f,const btRigidBody& a,const btRigidBody& b){
    double lambda=0;
    for(int i=0;i<f.dispatcher.getNumManifolds();++i){
        const auto& m=*f.dispatcher.getManifoldByIndexInternal(i);
        if(!((m.getBody0()==&a && m.getBody1()==&b)||(m.getBody0()==&b && m.getBody1()==&a)))continue;
        for(int j=0;j<m.getNumContacts();++j){
            const auto& p=m.getContactPoint(j);
            if(p.getDistance()>m.getContactProcessingThreshold())continue;
            CHECK(p.m_appliedImpulse>=0);lambda+=p.m_appliedImpulse;
        }
    }
    return lambda;
}
struct Watch final:btSolverHooks {
    const btTypedConstraint *left=nullptr,*right=nullptr,*native=nullptr;
    unsigned group[3]{},writes[3]{},sweeps[3]{},prepared=0,stopped=0,cancelAt=0;
    btSolverRowKey identify(const btTypedConstraint& c,int i)override{
        if(i)return {};
        if(&c==left)return {1,1};
        if(&c==right)return {2,1};
        if(&c==native)return {3,1};
        return {};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b)override{
        if(e.backend!=BT_HOOK_SI || e.interleaved)return false;
        for(int i=0;i<b.size();++i){
            btSolverRowSample row;
            if(!b.read(i,row) || !row.key.owner || row.key.owner>3)return false;
            const int side=int(row.key.owner)-1;
            if(e.kind==BT_HOOK_PREPARED){group[side]=e.group;++prepared;}
            if(e.group!=group[side])return false;
            if(e.kind==BT_HOOK_BEFORE){
                if((side==2)!=(e.phase==BT_HOOK_SINGLE))return false;
                if(side!=2 && e.iteration==0 && row.impulse!=0)return false;
                if(cancelAt && e.substep==cancelAt && e.phase==BT_HOOK_VELOCITY){
                    ++stopped;return false;
                }
                ++sweeps[side];
            }
            if(e.kind==BT_HOOK_WRITEBACK)++writes[side];
        }
        return true;
    }
};
struct Call {
    H w;
    D6TOptionsV2 o{D6T_ABI_V2,sizeof o,32,32,contact,0};
    D6XStepV2 tick=step;
    D6Status status=D6_OK;
    static int go(void* arg){
        auto& x=*static_cast<Call*>(arg);
        x.status=phases.step(x.w,&x.o,sizeof x.o,&x.tick,sizeof x.tick);
        return x.status==D6_OK?int(x.tick.substeps):-1;
    }
    void run(Case& f,Watch& watch,bool accept=true){
        const auto& si=f.sim.getSolverInfo();
        const int batch=si.m_minimumSolverBatchSize,n=si.m_numIterations;
        const int rc=btRunWithSolverHooks(f.sim,watch,go,this);
        CHECK(batch==si.m_minimumSolverBatchSize && n==si.m_numIterations);
        if(!accept){
            CHECK(rc<0 && status!=D6_OK);
            if(!watch.cancelAt){CHECK(!watch.prepared);++refused;}
            return;
        }
        OK(status);CHECK(rc==int(tick.substeps));
        CHECK(watch.sweeps[0]==64 && watch.writes[0]==1);
        if(watch.right)CHECK(watch.sweeps[1]==64 && watch.writes[1]==1);
        if(watch.native)CHECK(watch.sweeps[2]==1 && watch.writes[2]==1);
        D6TTraceV2 tr{};OK(phases.read(w,f.j,&tr,sizeof tr));
        CHECK(tr.integrated==2 && tr.count==1 && !tr.position_seed_rows && !tr.velocity_seed_rows);
    }
};
void logRow(const Watch& w,double impulse,double second,double va,double vb){
    std::fprintf(out,"%s,%d,%u,%u,%u,%u,%u,%u,%.17g,%.17g,%.17g,%.17g\n",
        scene,trial,w.group[0],w.group[1],w.group[2],w.sweeps[0],w.sweeps[1],w.sweeps[2],
        impulse,second,va,vb);
    ++records;
}
void merge(bool scaled){
    scene=scaled?"split_scaled":"split";
    Case f;auto& sim=f.sim;
    sim.getSolverInfo().m_numIterations=1;
    sim.getSolverInfo().m_minimumSolverBatchSize=128;
    btRigidBody b(1,nullptr,&f.shape,one),u(1,nullptr,&f.shape,one),
                v(1,nullptr,&f.shape,one),z(1,nullptr,&f.shape,one);
    add(f,b);for(auto* rb:{&u,&v,&z})add(f,*rb,0);
    f.body.setFriction(0);b.setFriction(0);
    f.d.desc.axis[0].motion=D6_FREE;
    f.d.desc.axis[0].drive={0,128,4,0,1};f.d.desc.axis[0].target_velocity=8;
    f.d.desc.limits_are_forces=1;
    if(scaled)f.d.desc.mass_scale.linear1=.5f;
    f.create();H hb=0,jb=0;OK(sim.track(b,hb));
    auto second=f.d;second.bodies[1]=hb;second.id++;
    OK(k.create(session,f.w,&second,sizeof second,0,&jb));
    auto* left=sim.getConstraint(0);auto* right=sim.getConstraint(1);
    btPoint2PointConstraint uv(u,v,zero,zero),vz(v,z,zero,zero);
    OK(d6::addBulletPGS(sim,uv,true));OK(d6::addBulletPGS(sim,vz,true));
    Call call{f.w};
    for(trial=0;trial<4;++trial){
        const bool touch=trial%2!=0;
        resetBody(f.body,zero,Y*.5f);resetBody(b,Y*(touch?.99f:4.f),-Y*.25f);
        resetBody(u,X*10,X);resetBody(v,X*10,zero);resetBody(z,X*10,zero);
        Watch w;w.left=left;w.right=right;w.native=&uv;
        if(trial==1){
            auto reject=call;reject.o.flags=D6T_NATIVE|D6T_RESTART;
            Watch bad=w;reject.run(f,bad,false);
            CHECK(u.getLinearVelocity()==X && f.body.getLinearVelocity()==Y*.5f);
        }
        call.run(f,w);
        CHECK((w.group[0]==w.group[1])==touch);
        CHECK(w.group[2]!=w.group[0] && w.group[2]!=w.group[1]);
        // One ordinary SI sweep on a disconnected chain. Either row order is legal.
        near(u.getLinearVelocity().x(),.5);
        near((u.getLinearVelocity()+v.getLinearVelocity()+z.getLinearVelocity()).x(),1);
        CHECK((v.getLinearVelocity()==X*.5f && z.getLinearVelocity()==zero)||
              (v.getLinearVelocity()==X*.25f && z.getLinearVelocity()==X*.25f));
        ++independent;
        const double p=normal(f,f.body,b);
        near(p,touch?.375:0);
        near(f.body.getLinearVelocity().y(),.5-p);near(b.getLinearVelocity().y(),-.25+p);
        for(auto* body:{&f.body,&b})near(body->getLinearVelocity().x(),4*step.dt*(scaled?.5:1));
        if(touch)++joins;else ++splits;
        logRow(w,p,0,f.body.getLinearVelocity().y(),b.getLinearVelocity().y());
    }
    sim.removeConstraint(&uv);sim.removeConstraint(&vz);
    OK(h.destroy(f.w,jb));OK(sim.untrack(hb));
    for(auto* rb:{&b,&u,&v,&z})sim.removeRigidBody(rb);
    f.close();
}
void stack(bool reverse){
    scene="stack";trial=int(reverse);
    Case f;f.create();
    btStaticPlaneShape floor(Y,0);
    btRigidBody support(0,nullptr,&floor,zero),top(1,nullptr,&f.shape,one);
    resetBody(f.body,Y*.49f,-Y);resetBody(top,Y*1.48f,-Y);
    if(reverse){add(f,top);add(f,support);}else{add(f,support);add(f,top);}
    Watch w;w.left=f.sim.getConstraint(0);
    Call call{f.w};call.run(f,w);
    const double base=normal(f,f.body,support),pair=normal(f,f.body,top);
    near(base,2);near(pair,1);
    near(f.body.getLinearVelocity().y(),base-pair-1);near(top.getLinearVelocity().y(),pair-1);
    logRow(w,base,pair,f.body.getLinearVelocity().y(),top.getLinearVelocity().y());++stacks;
    f.sim.removeRigidBody(&top);f.sim.removeRigidBody(&support);f.close();
}
void platform(int direction,bool anchor){
    scene=anchor?"anchor_contact":"platform";trial=direction;
    Case f;auto& sim=f.sim;
    const btTransform initial(btQuaternion::getIdentity(),-Y*.5f);
    btDefaultMotionState state(initial),pinState(initial);
    btBoxShape box(btVector3(6,.5f,6));
    btRigidBody support(0,&state,&box,zero),b(1,nullptr,&f.shape,one);
    // The adapter suppresses collisions between D6 endpoints. Keep the
    // shared X anchor independent of the moving Z contact surface.
    btRigidBody pin(0,&pinState,&f.shape,zero);
    support.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
    add(f,support);add(f,b);
    resetBody(f.body,-2*X+Y*.49f,-Y);resetBody(b,2*X+Y*.49f,-Y);
    H hs=0,hb=0,jb=0;
    if(anchor){
        pin.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
        add(f,pin,0);OK(sim.track(pin,hs));
        f.d.bodies[0]=hs;f.d.frame_space[0]=D6X_FRAME_COM;
    }
    f.d.desc.frame[0].p.x=-2;f.create();
    OK(sim.track(b,hb));auto d=f.d;d.bodies[1]=hb;d.id++;d.desc.frame[0].p.x=2;
    OK(k.create(session,f.w,&d,sizeof d,0,&jb));
    Watch w;w.left=sim.getConstraint(0);w.right=sim.getConstraint(1);
    Call call{f.w};call.o.flags|=D6T_KINEMATIC_CONTACTS;
    if(anchor){Watch bad=w;call.run(f,bad,false);call.o.flags|=D6T_KINEMATIC;}
    auto absent=call;absent.o.flags&=~unsigned(D6T_KINEMATIC_CONTACTS);
    absent.o.flags|=D6T_KINEMATIC;
    Watch bad=w;absent.run(f,bad,false);
    state.m_graphicsWorldTrans.setOrigin(initial.getOrigin()+Z*btScalar(direction*step.dt));
    if(anchor)pinState.m_graphicsWorldTrans.setOrigin(initial.getOrigin()+X*btScalar(direction*step.dt*.125));
    call.run(f,w);CHECK(w.group[0]!=w.group[1]);
    CHECK(support.getCenterOfMassTransform()==state.m_graphicsWorldTrans);
    near(support.getLinearVelocity().z(),direction);
    if(anchor)near(pin.getLinearVelocity().x(),direction*.125);
    const auto p=normal(f,f.body,support),q=normal(f,b,support);
    near(p,1,2e-4);near(q,1,2e-4);
    for(auto* body:{&b,&f.body}){
        CHECK(body->getLinearVelocity().z()*direction>.05);
        near(body->getLinearVelocity().x(),anchor?direction*.125:0);
    }
    logRow(w,p,q,f.body.getLinearVelocity().z(),b.getLinearVelocity().z());++platforms;
    OK(h.destroy(f.w,jb));OK(h.destroy(f.w,f.j));OK(sim.untrack(hb));OK(sim.untrack(f.a));
    if(anchor){OK(sim.untrack(hs));sim.removeRigidBody(&pin);}
    for(auto* body:{&f.body,&b,&support})sim.removeRigidBody(body);
    OK(sim.unbind());
}
void interrupted(){
    scene="cancel_second";trial=0;
    Case f;f.create();
    btStaticPlaneShape shape(Y,0);btRigidBody ground(0,nullptr,&shape,zero);add(f,ground);
    resetBody(f.body,Y*.49f,-Y+X);
    D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,D6C_CACHE|D6C_SNAPSHOT,0};
    OK(cache.configure(f.w,f.j,&opt,sizeof opt));
    Watch initial;initial.left=f.sim.getConstraint(0);
    auto* manager=f.sim.getSimulationIslandManager();
    manager->setSplitIslands(false);Call call{f.w};Watch bad=initial;call.run(f,bad,false);
    manager->setSplitIslands(true);
    Watch stop=initial;stop.cancelAt=2;call.tick.substeps=3;call.run(f,stop,false);
    CHECK(stop.stopped==1 && stop.writes[0]==1);
    D6XJointInfoV2 info{};OK(h.info(f.w,f.j,&info,sizeof info));CHECK(info.completed==1);
    D6CReportV2 report{};D6TTraceV2 tr{};
    CHECK(cache.report(f.w,f.j,&report,sizeof report)==D6X_NO_SAMPLE);
    CHECK(phases.read(f.w,f.j,&tr,sizeof tr)==D6X_NO_SAMPLE);
    resetBody(f.body,Y*.49f,-Y+X);call.tick.substeps=1;call.run(f,initial);
    OK(cache.report(f.w,f.j,&report,sizeof report));CHECK(!report.nonzero_seed_rows);
    OK(h.info(f.w,f.j,&info,sizeof info));CHECK(info.completed==2);
    const auto p=normal(f,f.body,ground);near(p,1);near(f.body.getLinearVelocity().x(),0);
    logRow(initial,p,0,info.completed,stop.stopped);++retries;
    f.sim.removeRigidBody(&ground);f.close();
}
// Two independent dynamic components touch the same static support.
// Only the D6 component may opt into cold contact impulse writeback.
unsigned isolated=0;
void separate(bool cross,bool native){
    scene=cross?"writeback_3A":"writeback_1";trial=native;
    Case f;auto& sim=f.sim;
    sim.setTgsIterations(32,32);sim.setTgsNativeFloatArithmetic(native);
    sim.getSolverInfo().m_numIterations=64;
    btStaticPlaneShape plane(Y,-.5f);
    btRigidBody support(0,nullptr,&plane),u(1,nullptr,&f.shape,one),
        b(1,nullptr,&f.shape,one),c(1,nullptr,&f.shape,one);
    resetBody(f.body,zero,-Y);resetBody(u,X*4,-Y);
    resetBody(b,zero,-Y);resetBody(c,zero,-Y);
    u.setRollingFriction(.1f); // No torsion permission on the paired island.
    u.setAngularVelocity(X);
    add(f,u);add(f,b,0);sim.addRigidBody(&support,1,1);
    btPoint2PointConstraint bridge(f.body,b,zero,zero);
    auto id=btTransform::getIdentity();
    btPhysXFixedConstraint fixed(f.body,c,id,id);
    f.create();OK(d6::addBulletPGS(sim,bridge,true));
    if(cross){add(f,c,0);OK(d6::addPhysXTGS(sim,fixed,true));}
    auto external=[&]() -> btManifoldPoint& {
        for(int i=0;i<f.dispatcher.getNumManifolds();++i){
            auto* m=f.dispatcher.getManifoldByIndexInternal(i);
            if(m->getBody0()==&u || m->getBody1()==&u){
                CHECK(m->getNumContacts()==1);
                return m->getContactPoint(0);
            }
        }
        throw std::runtime_error("independent plane contact not found");
    };
    sim.performDiscreteCollisionDetection();
    auto& cp=external();
    cp.m_appliedImpulse=7;cp.m_appliedImpulseLateral1=8;cp.m_appliedImpulseLateral2=9;
    D6TOptionsV2 opt{D6T_ABI_V2,sizeof opt,32,32,contact|(cross?unsigned(D6T_INTERLEAVED):0u),0};
    OK(phases.step(f.w,&opt,sizeof opt,&step,sizeof step));
    const auto impulse=normal(f,f.body,support);
    const auto& retained=external();
    near(retained.m_appliedImpulse,7);near(retained.m_appliedImpulseLateral1,8);
    near(retained.m_appliedImpulseLateral2,9);
    near(u.getLinearVelocity().y(),0);CHECK(u.getAngularVelocity().x()<1);
    CHECK(f.body.getIslandTag()!=u.getIslandTag());
    if(cross)CHECK(sim.getBulletPreparedContactRowCount()==2 && sim.getTgsPreparedRowCount()==6);
    const double vy=f.body.getLinearVelocity().y()+b.getLinearVelocity().y()+(cross?c.getLinearVelocity().y():0);
    near(impulse,2+int(cross)+vy);CHECK(impulse>1.9);
    std::fprintf(out,"%s,%d,%d,0,%d,0,0,0,%.17g,%.17g,%.17g,%.17g\n",scene,trial,
        f.body.getIslandTag(),u.getIslandTag(),impulse,double(retained.m_appliedImpulse),vy,
        double(u.getAngularVelocity().x()));
    if(cross){sim.removeConstraint(&fixed);sim.removeRigidBody(&c);}
    sim.removeConstraint(&bridge);sim.removeRigidBody(&b);sim.removeRigidBody(&u);
    sim.removeRigidBody(&support);f.close();++isolated;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"case,trial,d6_a,d6_b,native,sweeps_a,sweeps_b,sweeps_native,impulse_a,impulse_b,sample_a,sample_b\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    for(bool flag:{false,true}){
        merge(flag);stack(flag);
        for(int sign:{-1,1})platform(sign,flag);
    }
    interrupted();
    for(bool cross:{false,true})for(bool native:{false,true})separate(cross,native);
    CHECK(isolated==4);
    std::printf("CONTACT ISOLATION PASS separate=4\n");
    CHECK(records==15 && joins==4 && splits==4 && independent==8 && platforms==4 && stacks==2 && retries==1 && refused==9);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("ISLANDS PASS records=%u joins=%u splits=%u independent=%u platforms=%u stacks=%u retries=%u rejected=%u\n",
        records,joins,splits,independent,platforms,stacks,retries,refused);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"islands scene=%s trial=%d records=%u %s\n",scene,trial,records,e.what());return 1;
}
