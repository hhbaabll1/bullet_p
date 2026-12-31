#include "protocol.hpp"
#include "btBulletDynamicsCommon.h"
#include "btPhysXTwoPhase.h"
#include "btPhysXD6DriveConstraint.h"
#include "BulletCollision/CollisionDispatch/btManifoldResult.h"
#include <map>
#include <memory>
#include <cstdio>
#include <cmath>
#include <stdexcept>
#include <unistd.h>
physxbridge::D6Drive mapDrive(const D6DescV1&);
#include "bodies.hpp"
#include "joints.hpp"

static_assert(sizeof(btScalar)==4 && sizeof(physx::PxReal)==4);
namespace {
using namespace wire;
using Id=uint64_t;
btVector3 xyz(D6Vec3 v) {
    if(!std::isfinite(v.x)||!std::isfinite(v.y)||!std::isfinite(v.z))throw std::invalid_argument("nonfinite vector");
    return {v.x,v.y,v.z};
}
struct Scene {
    physxbridge::TwoPhaseContext ctx;
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatch{&config};
    btDbvtBroadphase broad;
    physxbridge::TwoPhasePGS solver{ctx};
    physxbridge::TwoPhaseWorld world{ctx,&dispatch,&broad,&solver,&config};
    D6OWorld desc{};
    std::map<Id,std::unique_ptr<Body>> bodies;
    std::map<Id,std::unique_ptr<Joint>> joints;
    std::map<Id,bool> valid;
    // The original motion array is transient. Keep only the last committed
    // values for an existing body, including both sides of the integration swap.
    struct Sample {
        bool current=false;
        D6Vec3 v{},w{},vf{},wf{};
        bool integrated=false;
    };
    std::map<const btRigidBody*,Sample> samples;
    using Pair=std::pair<const btCollisionObject*,const btCollisionObject*>;
    std::map<Pair,D6OConveyor> belts;
    static Scene* live;
    static bool conveyor(btManifoldPoint& cp,const btCollisionObjectWrapper* a,int,int,
                         const btCollisionObjectWrapper* b,int,int) {
        const auto pair=Pair(a->getCollisionObject(),b->getCollisionObject());
        auto it=live->belts.find(pair);
        float dir=1;
        if(it==live->belts.end()){ it=live->belts.find({pair.second,pair.first});dir=-1; }
        if(it==live->belts.end())return false;
        const auto& d=it->second;
        cp.m_contactPointFlags|=BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED;
        cp.m_lateralFrictionDir1=xyz(d.tangent[0]);cp.m_lateralFrictionDir2=xyz(d.tangent[1]);
        cp.m_contactMotion1=d.motion[0]*dir;cp.m_contactMotion2=d.motion[1]*dir;
        cp.m_frictionCFM=0;
        return true;
    }
    Scene(){
        live=this;gContactAddedCallback=conveyor;
#ifdef D6O_INJECT
        world.setInternalTickCallback([](btDynamicsWorld* w,btScalar){
            auto& self=*static_cast<Scene*>(w->getWorldUserInfo());
            if(++self.ticks==2) throw std::runtime_error("test only: second post-tick");
        },this,false);
#endif
    }
#ifdef D6O_INJECT
    unsigned ticks=0;
#endif
    ~Scene(){
        for(auto& j:joints) world.removeConstraint(&j.second->raw());
        joints.clear();
        for(auto& b:bodies) world.removeRigidBody(&b.second->raw());
        bodies.clear();gContactAddedCallback=nullptr;live=nullptr;
    }
    btRigidBody& body(Id id){
        if(!id)return btTypedConstraint::getFixedBody();
        auto i=bodies.find(id);
        if(i==bodies.end())throw D6Status(D6O_NO_BODY);
        return i->second->raw();
    }
    Joint& joint(Id id){
        auto it=joints.find(id);
        if(it==joints.end())throw D6Status(D6X_NO_JOINT);
        return *it->second;
    }
    void configure(const D6OWorld& d){
        if(d.reserved||(d.flags&~D6O_CONTEXT_MASK)||d.split_impulse>1||d.iterations<=0||d.position_iterations<=0||
            d.velocity_iterations<=0||(d.solver_mode&~0x1ff7))
            throw std::invalid_argument("invalid world flags or iteration count");
        for(float f:{d.erp,d.erp2,d.cfm,d.friction_erp,d.friction_cfm,d.restitution_threshold})
            if(!std::isfinite(f)||f<0)throw std::invalid_argument("invalid solver coefficient");
        world.setGravity(xyz(d.gravity));
        ctx.positionIterations=d.position_iterations;ctx.velocityIterations=d.velocity_iterations;
        const auto f=d.flags;
        ctx.restartPgsVelocityFromZero=f&D6O_RESTART;
        ctx.warmStartPgs=f&D6O_WARM;
        ctx.useStoredPgsImpulseDelta=f&D6O_STORED;
        ctx.allowScaledPgsWarmStart=f&D6O_SCALED;
        ctx.allowMixedPreprocessCache=f&D6O_MIXED;
        ctx.allowPreparedRowCache=f&D6O_PREPARED;
        ctx.allowPreparedBasisChange=f&D6O_BASIS_CHANGE;
        ctx.solvePgsIslandsSeparately=f&D6O_ISLANDS;
        ctx.allowPgsContacts=f&D6O_CONTACTS;
        ctx.allowKinematicPgsContacts=f&D6O_KINEMATIC_CONTACTS;
        ctx.allowTorsionalPgsFriction=f&D6O_TORSION;
        ctx.allowPgsContactMotion=f&D6O_CONTACT_MOTION;
        ctx.allowAnisotropicPgsFriction=f&D6O_ANISOTROPIC;
        ctx.allowAnisotropicPgsRollingFriction=f&D6O_ANISOTROPIC_ROLLING;
        ctx.rollbackFailedPgsStep=f&D6O_ROLLBACK;
        ctx.allowKinematicPgsAnchors=f&D6O_KINEMATIC_ANCHORS;
        ctx.allowMovingPgsWarmStart=f&D6O_MOVING;
        ctx.allowMovingMixedPgsWarmStart=f&D6O_MOVING_MIXED;
        auto& info=world.getSolverInfo();
        info.m_numIterations=d.iterations;info.m_solverMode=d.solver_mode;
        info.m_splitImpulse=d.split_impulse;info.m_erp=d.erp;info.m_erp2=d.erp2;
        info.m_globalCfm=d.cfm;info.m_frictionERP=d.friction_erp;info.m_frictionCFM=d.friction_cfm;
        info.m_restitutionVelocityThreshold=d.restitution_threshold;
        desc=d;
    }
    void step(const D6OStep& d,Reply& r){
        if(d.reserved)throw std::invalid_argument("reserved step field");
        auto p=ctx.positionPhases,v=ctx.velocityPhases;
        auto t=ctx.completedFeedbackSubsteps;
        D6OStats s{};s.version=D6X_ABI_V2;s.size=sizeof s;
        for(auto& kv:valid)kv.second=false;
        for(auto& kv:samples)kv.second.current=false;
        // One public step, including the original accumulator, clearing, preflight,
        // candidate publication, and bounded multi-substep rollback.
        s.requested=world.stepSimulation(d.dt,d.max_substeps,d.fixed_dt);
        s.position_phases=ctx.positionPhases-p;s.velocity_phases=ctx.velocityPhases-v;
        s.completed=ctx.completedFeedbackSubsteps-t;s.total=ctx.completedFeedbackSubsteps;
        s.manifolds=dispatch.getNumManifolds();
        for(unsigned i=0;i<s.manifolds;i++)s.contacts+=dispatch.getManifoldByIndexInternal(i)->getNumContacts();
        if(s.completed && s.position_phases){
            auto pack=[](const btVector3& v)->D6Vec3{return {v.x(),v.y(),v.z()};};
            for(auto& m:ctx.motion){
                auto it=samples.find(m.body);
                if(it!=samples.end() && m.integrated)
                    it->second={true,pack(m.linear),pack(m.angular),pack(m.finalLinear),pack(m.finalAngular),true};
            }
            auto has=[&](const btRigidBody* b){
                auto it=samples.find(b);return it!=samples.end() && it->second.current;
            };
            for(auto& j:joints){
                auto& q=j.second->raw();
                valid.at(j.first)=has(&q.getRigidBodyA())||has(&q.getRigidBodyB());
            }
        }
        r.put(s);
    }
    D6Status run(const Command& cmd,Reply& r){
        const auto id=cmd.id;
        switch(cmd.op){
        case Open:case Configure:configure(cmd.get<D6OWorld>());break;
        case GetWorld:r.put(desc);break;
        case AddBody:{
            auto d=cmd.get<D6OBody>();
            if(!d.id)return D6_INVALID;
            if(bodies.count(d.id))return D6X_DUPLICATE_ID;
            auto it=bodies.emplace(d.id,std::make_unique<Body>(d)).first;
            auto* obj=&it->second->raw();
            try{samples.try_emplace(obj);world.addRigidBody(obj,d.group,d.mask);}
            catch(...){samples.erase(obj);bodies.erase(it);throw;}
            break;
        }
        case RemoveBody:{
            if(!bodies.count(id))return D6O_NO_BODY;
            for(auto& j:joints)for(auto b:j.second->config.bodies)if(id==b)return D6_BUSY;
            auto* obj=&body(id);
            for(auto it=belts.begin();it!=belts.end();){
                if(it->first.first==obj||it->first.second==obj)it=belts.erase(it);else ++it;
            }
            world.removeRigidBody(obj);samples.erase(obj);bodies.erase(id);break;
        }
        case Change:{
            auto d=cmd.get<D6OChange>();
            if(!bodies.count(d.id))return D6O_NO_BODY;
            if(d.reserved)return D6_INVALID;
            bodies.at(d.id)->apply(d);
            if(d.action==D6O_POSE||d.action==D6O_KINEMATIC_TARGET)world.updateSingleAabb(&body(d.id));
            break;
        }
        case State:{
            if(!bodies.count(id))return D6O_NO_BODY;
            D6OState s{};s.version=D6X_ABI_V2;s.size=sizeof s;s.id=id;
            bodies.at(id)->read(s);
            const auto& p=samples.at(&body(id));
            if(p.current){
                s.motion_valid=1;s.integrated=p.integrated;s.motion_substep=ctx.completedFeedbackSubsteps;
                s.position_linear=p.v;s.position_angular=p.w;s.final_linear=p.vf;s.final_angular=p.wf;
            }
            r.put(s);break;
        }
        case AddJoint:case Update:{
            auto d=cmd.get<D6OJoint>();
            if(!d.id||d.bodies[0]==d.bodies[1]||d.reserved||d.disable_collision>1)return D6_INVALID;
            if(cmd.op==Update){
                auto& j=joint(d.id);auto& c=j.config;
                if(c.kind!=d.kind||c.bodies[0]!=d.bodies[0]||c.bodies[1]!=d.bodies[1]||c.disable_collision!=d.disable_collision)return D6_INVALID;
                j.update(d);valid.at(d.id)=false;break;
            }
            if(joints.count(d.id))return D6X_DUPLICATE_ID;
            auto& a=body(d.bodies[0]);auto& b=body(d.bodies[1]);
            if(a.isStaticOrKinematicObject() && b.isStaticOrKinematicObject())return D6_INVALID;
            auto value=std::make_unique<Joint>(ctx,a,b,d);
            valid[d.id]=false;
            auto it=joints.emplace(d.id,std::move(value)).first;
            try{world.addConstraint(&it->second->raw(),d.disable_collision);}
            catch(...){joints.erase(it);valid.erase(d.id);throw;}
            break;
        }
        case RemoveJoint:world.removeConstraint(&joint(id).raw());joints.erase(id);valid.erase(id);break;
        case Control:joint(id).control(cmd.action,cmd.seed);valid.at(id)=false;break;
        case Result:{
            D6OResult o{};o.version=D6X_ABI_V2;o.size=sizeof o;o.id=id;
            auto& j=joint(id);j.read(o,valid.at(id));r.put(o);break;
        }
        case GetJoint:r.put(joint(id).config);break;
        case Step:step(cmd.get<D6OStep>(),r);break;
        case Conveyor:{
            auto d=cmd.get<D6OConveyor>();
            if(!d.bodies[0]||!d.bodies[1]||d.bodies[0]==d.bodies[1])return D6_INVALID;
            for(int i=0;i<2;i++){xyz(d.tangent[i]);if(!std::isfinite(d.motion[i]))return D6_INVALID;}
            auto& a=body(d.bodies[0]);auto& b=body(d.bodies[1]);
            belts.erase({&b,&a});belts[{&a,&b}]=d;
            a.setCollisionFlags(a.getCollisionFlags()|btCollisionObject::CF_CUSTOM_MATERIAL_CALLBACK);
            break;
        }
        default:return D6_UNSUPPORTED;
        }
        return D6_OK;
    }
};
Scene* Scene::live=nullptr;
}
int main(){
    constexpr int fd=3;
    Scene scene;
    for(;;){
        wire::Command c{};
        if(wire::readPacket(fd,&c,sizeof c)!=sizeof c || c.tag!=wire::magic)return 2;
        if(c.op==wire::Stop)return 0;
        wire::Reply r{};
        try { r.rc=scene.run(c,r); }
        catch(D6Status code){ r.rc=code; }
        catch(const std::invalid_argument& e){r.rc=D6_INVALID;std::snprintf(r.message,sizeof r.message,"%s",e.what());}
        catch(const std::exception& e){r.rc=D6_SOURCE_REJECTED;std::snprintf(r.message,sizeof r.message,"%s",e.what());}
        catch(...){r.rc=D6_INTERNAL;}
        if(!wire::sendPacket(fd,&r,wire::offset+r.count))return 3;
    }
}
