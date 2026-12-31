// A real SI island is separate from a topologically independent system in
// a common interleaved/TGS batch. Record actual group IDs in both cases.
#define main prior_rollback_main
#include "rollback.cpp"
#undef main
#include <d6lr/host.h>

namespace {
const char* points18[]={"prepared","position","velocity","writeback"};
unsigned point18=0,target18=0;

struct Observe18 final:btSolverHooks {
    const btTypedConstraint* motor[3]{};
    unsigned cancel=0,hit=0,group[3]{},seeds=0,writes=0,prepared=0,priorWrites=0;
    unsigned groupAtStop=0;
    double lambda=0;
    btSolverBatch expired;
    btSolverRowKey identify(const btTypedConstraint& q,int source)override{
        if(source==0)for(unsigned i=0;i<3;++i)if(motor[i]==&q)return {i+1,1};
        return {};
    }
    bool batch(const btSolverEvent& e,const btSolverBatch& b)override{
        if(!e.substep || e.backend!=(paired()?BT_HOOK_SI:BT_HOOK_TGS))return false;
        for(int j=0;j<b.size();++j){
            btSolverRowSample x;
            if(!b.read(j,x) || !x.key.owner || x.key.owner>3)return false;
            const unsigned i=unsigned(x.key.owner-1),bit=1u<<i;
            if(e.substep==1){
                if(e.kind==BT_HOOK_PREPARED){group[i]=e.group;prepared|=bit;}
                if(e.kind==BT_HOOK_WRITEBACK)writes|=bit;
                if(e.kind==BT_HOOK_BEFORE && e.phase==BT_HOOK_POSITION &&
                   e.iteration==0 && x.impulse!=0)seeds|=bit;
            }
            if(cancel!=e.substep)continue;
            const bool trigger=(point18==0 && e.kind==BT_HOOK_PREPARED)
                || (point18==1 && e.kind==BT_HOOK_AFTER && e.phase==BT_HOOK_POSITION)
                || (point18==2 && e.kind==BT_HOOK_AFTER && e.phase==BT_HOOK_VELOCITY)
                || (point18==3 && e.kind==BT_HOOK_WRITEBACK);
            if(i==target18 && trigger){
                ++hit;groupAtStop=e.group;lambda=x.impulse;expired=b;return false;
            }
        }
        if(e.substep==cancel && e.kind==BT_HOOK_WRITEBACK)++priorWrites;
        return true;
    }
    unsigned groups()const{
        return 1u+unsigned(group[0]!=group[1])+unsigned(group[2]!=group[0] && group[2]!=group[1]);
    }
};

struct Component18 {
    btRigidBody motor,peer,link;
    btPoint2PointConstraint point;
    btPhysXFixedConstraint fixed;
    H a=0,b=0,c=0,j=0;
    explicit Component18(btCollisionShape& shape):
        motor(1,nullptr,&shape,one),peer(1,nullptr,&shape,one),link(1,nullptr,&shape,one),
        point(motor,peer,zero,zero),fixed(motor,link,btTransform::getIdentity(),btTransform::getIdentity()){}
    void add(Rig& f,unsigned index){
        auto addBody=[&](btRigidBody& rb,H& handle){
            rb.setFlags(0);rb.setActivationState(DISABLE_DEACTIVATION);
            const btTransform p(btQuaternion::getIdentity(),btVector3(0,4*index,0));
            rb.setCenterOfMassTransform(p);rb.setInterpolationWorldTransform(p);
            f.sim.addRigidBody(&rb,1,0);OK(f.sim.track(rb,handle));
        };
        addBody(motor,a);
        auto d=f.d;d.bodies[1]=a;d.id+=index;d.desc.frame[0].p.y=4*index;
        d.desc.axis[0].drive={0,128,float(8+index*4),0,1};
        OK(k.create(session,f.w,&d,sizeof d,0,&j));
        if(withPoint()){addBody(peer,b);OK(d6::addBulletPGS(f.sim,point,true));}
        if(withFixed()){addBody(link,c);OK(d6::addPhysXTGS(f.sim,fixed,true));}
        OK(life.capacity(f.w,j,8));
        D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,D6C_SNAPSHOT|D6C_CACHE|D6C_APPLY,0};
        OK(cache.configure(f.w,j,&opt,sizeof opt));
    }
    void remove(Rig& f){
        if(withFixed()){f.sim.removeConstraint(&fixed);OK(f.sim.untrack(c));f.sim.removeRigidBody(&link);}
        if(withPoint()){f.sim.removeConstraint(&point);OK(f.sim.untrack(b));f.sim.removeRigidBody(&peer);}
        OK(h.destroy(f.w,j));OK(f.sim.untrack(a));f.sim.removeRigidBody(&motor);
    }
    void match(const Component18& other)const{
        Image(other.motor).match(motor);
        if(withPoint())Image(other.peer).match(peer);
        if(withFixed())Image(other.link).match(link);
    }
    double momentum()const{
        return double(motor.getLinearVelocity().x())+(withPoint()?double(peer.getLinearVelocity().x()):0)
            +(withFixed()?double(link.getLinearVelocity().x()):0);
    }
};

struct Multiple18:Rig {
    Component18 mid{shape},last{shape};
    const btTypedConstraint* motor[3]{};
    explicit Multiple18(bool ref):Rig(ref){
        motor[0]=sim.getConstraint(0);
        int slot=sim.getNumConstraints();mid.add(*this,1);motor[1]=sim.getConstraint(slot);
        slot=sim.getNumConstraints();last.add(*this,2);motor[2]=sim.getConstraint(slot);
        if(!ref)OK(d6r_protect(w,2));
    }
    void finish18(){
        if(!reference)OK(d6r_protect(w,0));
        last.remove(*this);mid.remove(*this);finish();
    }
    void run18(Observe18& observer,bool inject){
        for(int i=0;i<3;++i)observer.motor[i]=motor[i];
        observer.cancel=inject?2:0;request.substeps=inject?3:1;
        const auto batch=sim.getSolverInfo().m_minimumSolverBatchSize;
        const int code=btRunWithSolverHooks(sim,observer,Rig::invoke,static_cast<Rig*>(this));
        CHECK(batch==sim.getSolverInfo().m_minimumSolverBatchSize);
        if(observer.prepared!=7||observer.writes!=7)std::fprintf(stderr,"why=%s ref=%d result=%d code=%d mask=%u/%u groups=%u/%u/%u\n",sim.getTgsStatus().m_message,int(reference),int(result),code,observer.prepared,observer.writes,observer.group[0],observer.group[1],observer.group[2]);
        CHECK(observer.prepared==7 && observer.writes==7);
        if(mode==0)CHECK(observer.groups()==3);
        if(inject){
            CHECK(code<0 && result!=D6_OK && observer.hit==1 && observer.groupAtStop);
            CHECK(!observer.expired.valid());
            CHECK(observer.seeds==7);
            if(point18==1 || point18==2)CHECK(std::abs(observer.lambda)>0);
        }else{
            OK(result);CHECK(code==1 && !observer.hit && !observer.seeds);
        }
    }
    void testLoad(){
        body.applyCentralForce(2*X);mid.motor.applyCentralForce(4*X);last.motor.applyCentralForce(6*X);
    }
    void check18(const Multiple18& ref,bool retried){
        match(ref);mid.match(ref.mid);last.match(ref.last);
        const unsigned done=retried?2u:1u;
        D6LStatsV2 stat{};OK(life.stats(w,&stat,sizeof stat));
        CHECK(stat.committed==done && stat.rolled_back==2 && !stat.failed);
        const H self[]={j,mid.j,last.j},control[]={ref.j,ref.mid.j,ref.last.j};
        for(int i=0;i<3;++i){
            D6LSampleV2 sa[8]{},sb[8]{};uint32_t na=0,nb=0;
            OK(life.history(w,self[i],sa,sizeof sa[0],8,&na));
            OK(life.history(ref.w,control[i],sb,sizeof sb[0],8,&nb));
            CHECK(na==done && nb==done);
            for(unsigned u=0;u<na;++u){
                CHECK(sa[u].sequence==u+1 && sb[u].sequence==u+1);
                CHECK(sa[u].revision==sb[u].revision && sa[u].backend==sb[u].backend);
                CHECK(!sa[u].broken && !sb[u].broken);
                CHECK(sa[u].force[1][0]==sb[u].force[1][0] && std::abs(sa[u].force[1][0])>0);
                CHECK(sa[u].linear_impulse[1][0]==sb[u].linear_impulse[1][0]);
            }
            D6XJointInfoV2 info{};OK(h.info(w,self[i],&info,sizeof info));
            CHECK(info.completed==done && !info.broken && info.enabled);
            D6CReportV2 cp{};
            if(!retried){
                CHECK(!info.batch_valid);
                CHECK(cache.report(w,self[i],&cp,sizeof cp)==D6X_NO_SAMPLE);
                if(paired()){
                    D6TTraceV2 trace{};
                    CHECK(phases.read(w,self[i],&trace,sizeof trace)==D6X_NO_SAMPLE);
                }
            }else{
                OK(cache.report(w,self[i],&cp,sizeof cp));
                CHECK(cp.route==routes[mode] && cp.active_count==1);
                CHECK(!cp.position_seed_rows && !cp.velocity_seed_rows && !cp.nonzero_seed_rows);
            }
        }
    }
};

void exercise18(){
    stage="initialize";Multiple18 actual(false),ref(true);
    Observe18 warm,base,fault,retry,clean;
    stage="commit";actual.run18(warm,false);ref.run18(base,false);
    actual.testLoad();ref.testLoad();
    stage="inject";actual.run18(fault,true);const int status=actual.result;
    stage="compare_undo";actual.check18(ref,false);
    const double before[]={actual.momentum(),actual.mid.momentum(),actual.last.momentum()};
    for(auto id:{ref.j,ref.mid.j,ref.last.j})OK(cache.clear(ref.w,id));
    stage="compare_retry";actual.run18(retry,false);ref.run18(clean,false);actual.check18(ref,true);
    const double after[]={actual.momentum(),actual.mid.momentum(),actual.last.momentum()};
    for(int i=0;i<3;++i)CHECK(std::abs(after[i]-before[i]-(10+6*i)*step.dt)<4e-6);
    std::fprintf(out,"%s,%u,%u,%s,%u,%u,%u,%u,%u,%u,%u,%d,%.17g,%u,%u,%.17g,%.17g,%.17g\n",
        names[mode],native,target18,points18[point18],fault.groups(),fault.group[0],fault.group[1],
        fault.group[2],fault.groupAtStop,fault.priorWrites,fault.hit,status,fault.lambda,
        fault.seeds,retry.seeds,after[0],after[1],after[2]);
    ++records;
    stage="release";actual.finish18();ref.finish18();
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"route,native,target,stage,groups,first,middle,last,stop_group,prior_writes,aborts,status,lambda,warm_mask,retry_mask,px0,px1,px2\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    OK(d6l_query(D6L_ABI_V2,sizeof life,&life));
    for(mode=0;mode<4;++mode)for(native=0;native<2;++native)
        for(point18=0;point18<4;++point18)for(target18=0;target18<3;++target18)exercise18();
    CHECK(records==96);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("ISLANDS18 PASS cases=%u aborts=%u retries=%u\n",records,records,records);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"islands18 mode=%u native=%u target=%u phase=%u stage=%s records=%u %s\n",
        mode,native,target18,point18,stage,records,e.what());
    return 1;
}
