// Optional generic 1D extension for the isolated host. No engine-specific
// descriptor, callback into a foreign solver, or change to btTypedConstraint.
#ifndef BT_BACKEND_PREPARATION_H
#define BT_BACKEND_PREPARATION_H
#include <LinearMath/btVector3.h>
#include "btRowProgram.h"
// Indexed in actual prepared order. The owner supplies an optional bounded
// total. SI/TGS continue to apply that total via the existing batch machinery.
struct btCachePort {
    typedef bool (*Supply)(void*,int,btScalar&);
    Supply supply=nullptr;
    void* state=nullptr;
    unsigned slot=0,positions=0,velocities=0;
    bool mixed=false,cpu=false,native=false,groupScaled=false,single=false;
};
class btPhysXTgsDynamicsWorld;
bool btCacheHooksActive(const btPhysXTgsDynamicsWorld* w);
unsigned btCacheVersion();
// Per-call lifetime. No adapter descriptors, stored world pointer or joint
// handles are added to a Bullet object. Compiled only into this host copy.
#include <unordered_map>
#include <unordered_set>
#include <functional>
#include <vector>
class btRigidBody;
class btTypedConstraint;
class btConstraintSolver;
struct btPrepared1D;
#include <stdint.h>
namespace btTwo {
typedef std::vector<uintptr_t> Peers;
const Peers* nativePeers();
struct Motion {
    btVector3 linear,angular,finalLinear,finalAngular;
    bool integrated=false;
};
struct Pair {
    btScalar position=0,velocity=0,velocitySeed=0;
    bool positionApplied=false,velocityApplied=false,hasVelocity=false;
};
struct Cut {
    unsigned bytes=0,mask=0;
    double sample[7][6]{};
};
struct Session {
    bool ordered=false,continuous=false;
    unsigned spatial=0,ordinal=0;
    std::unordered_map<btRigidBody*,Cut> cuts;
    btPhysXTgsDynamicsWorld* world=nullptr;
    btConstraintSolver* solver=nullptr;
    int positions=0,velocities=0;
    unsigned flags=0;
    bool interleaved=false,single=false;
    bool kinematicContacts=false,torsion=false,contactMotion=false,anisotropic=false,anisotropicRolling=false;
    std::unordered_set<const void*> contactPairs;
    std::vector<unsigned char> controlled;
    bool native=false,contacts=false;
    std::vector<btScalar> normalVelocity;
    bool restart=false,warm=false,allowScaled=false,kinematic=false;
    std::unordered_set<const btTypedConstraint*> owners;
    std::unordered_map<const btPrepared1D*,Pair> history;
    std::unordered_map<btRigidBody*,Motion> motion;
    std::function<bool()> preflight;
    std::vector<std::function<void(bool)>> stage;
};
extern thread_local Session* current;
#if defined(BT_USE_DOUBLE_PRECISION)
extern "C" bool d6vAdvance32(const double*,const double*,double,double*);
extern "C" bool d6vLoad32(const double*,unsigned,double,double,double*);
#endif
template<class Transform> inline void copyPose(double* out,const Transform& t){
    for(int i=0;i<3;++i){
        out[i]=t.getOrigin()[i];
        for(int j=0;j<3;++j)out[3+i*3+j]=t.getBasis()[i][j];
    }
}
inline unsigned width(const Session& p,btRigidBody* b){
    auto i=p.cuts.find(b);
    return i==p.cuts.end()?sizeof(btScalar):i->second.bytes;
}
inline btVector3 sum(unsigned bytes,const btVector3& a,const btVector3& b,const btVector3& c){
    if(bytes!=4)return (a+b)+c;
    btVector3 out(0,0,0);
    for(int i=0;i<3;++i)out[i]=(float(a[i])+float(b[i]))+float(c[i]);
    return out;
}
template<class Pool> inline void record(Session& p,Pool& pool,unsigned slot){
    if(!p.ordered)return;
    for(int i=0;i<pool.size();++i){
        const auto& b=pool[i];
        auto it=p.cuts.find(b.m_originalBody);
        if(it==p.cuts.end())continue;
        auto& cut=it->second;
        const auto& l=slot==0?b.m_linearVelocity:slot==1?b.m_externalForceImpulse:b.getDeltaLinearVelocity();
        const auto& a=slot==0?b.m_angularVelocity:slot==1?b.m_externalTorqueImpulse:b.getDeltaAngularVelocity();
        cut.mask|=1u<<slot;
        for(int k=0;k<3;++k){
            cut.sample[slot][k]=l[k];
            cut.sample[slot][3+k]=a[k];
        }
    }
}
template<class Pool> inline void start(Session& p,Pool& pool){
    if(!p.ordered)return;
    record(p,pool,0);record(p,pool,1);record(p,pool,p.single?5:2);
}
unsigned version();
inline Session* get(const btPhysXTgsDynamicsWorld* w) {
    return current && current->world==w ? current : nullptr;
}
}
// A prepared TGS group can share one immutable topology record across all
// participating joints. Compare once per previous group, without a digest
// collision or a copy of the whole world per joint.
#include <memory>
namespace btTwo {
extern thread_local const btPhysXTgsDynamicsWorld* protectedWorld;
unsigned lifecycleVersion();
unsigned contactVersion();
unsigned tgsHistoryVersion();
struct TgsLayout {
    Peers members;
    std::vector<int> schedule;
    std::vector<btScalar> settings;
};
using LayoutRef=std::shared_ptr<const TgsLayout>;
struct TgsWindow {
    const btPhysXTgsDynamicsWorld* world;
    LayoutRef layout,previous;
    bool topology=false,policy=false;
    TgsWindow* parent;
    static TgsWindow*& top(){
        static thread_local TgsWindow* current=nullptr;
        return current;
    }
    TgsWindow(const btPhysXTgsDynamicsWorld* w,const LayoutRef& now)
        :world(w),layout(now),parent(top()){top()=this;}
    ~TgsWindow(){top()=parent;}
    TgsWindow(const TgsWindow&)=delete;
    TgsWindow& operator=(const TgsWindow&)=delete;
    void check(LayoutRef& old,bool& changed,bool& settingsChanged){
        if(!old || !layout){
            changed=bool(old)!=bool(layout);
        }else{
            if(previous!=old){
                previous=old;
                topology=previous->members!=layout->members;
                policy=!topology && (previous->schedule!=layout->schedule ||
                                     previous->settings!=layout->settings);
            }
            changed=topology;
            settingsChanged=policy;
        }
        old=layout;
    }
};
}
struct btPrepared1D {
    btCachePort cache;
    btRowProgram program;
    btVector3 arm[2],correction[2],locked[2],spin[2];
    bool ready=false;
    int positionSweeps=0,positionCount=0,velocityCount=0;
    btScalar dt=0,h=0,response=0,initialSpeed=0,kinematicSpeed=0,targetVelocity=0;
    btScalar initialBias=0,biasScale=0,maxBias=0,velocityMultiplier=0;
    btScalar lower=0,upper=0,inverseDiagonal=0,cfm=0,positionRhs=0,velocityRhs=0;
    btScalar lastPositionRhs=0,lastVelocityRhs=0,positionImpulse=0,velocityImpulse=0;
    btPrepared1D() {
        for(int i=0;i<2;++i){arm[i].setZero();correction[i].setZero();locked[i].setZero();spin[i].setZero();}
    }
};
// Link-time guard against accidentally pairing the new binding with a
// previous host archive that cannot interpret projected 1D rows.
unsigned btBackendPreparationVersion();
class btBackendPreparation {
public:
    virtual ~btBackendPreparation() {}
    // Stable object-owned storage for the current solve. Never retain it
    // beyond the owner's current physical substep.
    virtual btPrepared1D* prepared1D(int active)=0;
};
#endif
