// Independent SDK executable, no Bullet library or D6 bridge. The raw test
// uses the original extension connector only in this version-pinned test.
#include <PxPhysicsAPI.h>
#include <ExtD6Joint.h>
#include "final_cases.hpp"
#include "final_rows.hpp"

namespace {
using namespace physx;
using namespace finalcase;
#define require(x) do { if (!(x)) throw std::runtime_error("SDK check failed " #x); } while(0)
struct Errors : PxErrorCallback {
    unsigned count=0;
    void reportError(PxErrorCode::Enum code,const char* msg,const char* file,int line) override {
        ++count;
        std::fprintf(stderr,"%s:%d SDK %d %s\n",file,line,int(code),msg);
    }
};
void setup(PxD6Joint& j,Mode m) {
    for (int i=0;i<6;++i) j.setMotion(PxD6Axis::Enum(i),PxD6Motion::eFREE);
    if (m==LockX || m==LockTwist)
        j.setMotion(m==LockX?PxD6Axis::eX:PxD6Axis::eTWIST,PxD6Motion::eLOCKED);
    if (m==LimitX) {
        j.setMotion(PxD6Axis::eX,PxD6Motion::eLIMITED);
        PxJointLinearLimitPair l(PxTolerancesScale(),-.0625f,.0625f);
        l.bounceThreshold=2;
        j.setLinearLimit(PxD6Axis::eX,l);
    }
    if (m==DriveX || m==DriveTwist) {
        PxD6JointDrive d(0,128,16,false);
        j.setDrive(m==DriveX?PxD6Drive::eX:PxD6Drive::eTWIST,d);
        j.setDriveVelocity(PxVec3(m==DriveX?8.f:0.f,0,0),PxVec3(m==DriveTwist?8.f:0.f,0,0));
        j.setConstraintFlag(PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES,true);
        require(j.getConstraintFlags().isSet(PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES));
    }
}
PxRigidActor* actor(PxPhysics& px,float m,float v,float w) {
    if (!m) return px.createRigidStatic(PxTransform(PxIdentity));
    auto* a=px.createRigidDynamic(PxTransform(PxIdentity));
    require(a);
    a->setMass(m);a->setMassSpaceInertiaTensor(PxVec3(1));
    a->setLinearDamping(0);a->setAngularDamping(0);a->setSleepThreshold(0);
    a->setLinearVelocity(PxVec3(v,0,0));a->setAngularVelocity(PxVec3(w,0,0));
    a->setMaxAngularVelocity(64);a->setSolverIterationCounts(4,1);
    return a;
}
void run(PxPhysics& px,PxCpuDispatcher& cpu,const Case& c,bool tgs) {
    PxSceneDesc desc(px.getTolerancesScale());
    desc.cpuDispatcher=&cpu;
    desc.filterShader=PxDefaultSimulationFilterShader;
    desc.solverType=tgs?PxSolverType::eTGS:PxSolverType::ePGS;
    desc.gravity=PxVec3(0);
    auto* scene=px.createScene(desc);
    require(scene && scene->getSolverType()==desc.solverType);
    auto* a=actor(px,c.massA,c.vxA,c.wxA);
    auto* b=actor(px,c.massB,c.vxB,c.wxB);
    scene->addActor(*a);scene->addActor(*b);
    auto* j=PxD6JointCreate(px,a,PxTransform(PxIdentity),b,PxTransform(PxIdentity));
    require(j);
    setup(*j,c.mode);
    for (int i=1;i<=steps;++i) {
        scene->simulate(dt);
        PxU32 code=0;
        require(scene->fetchResults(true,&code) && !code);
        for (int k=0;k<2;++k) {
            auto* r=k?b:a;
            const auto p=r->getGlobalPose();
            auto* d=r->is<PxRigidDynamic>();
            auto v=d?d->getLinearVelocity():PxVec3(0);
            auto w=d?d->getAngularVelocity():PxVec3(0);
            require(p.isValid() && v.isFinite() && w.isFinite() && (!d || !d->isSleeping()));
            for (int l=1;l<3;++l)
                require(std::abs(p.p[l])+std::abs((l==1?p.q.y:p.q.z))+std::abs(v[l])+std::abs(w[l])<1e-6f);
            emit(tgs?"sdk_tgs":"sdk_pgs",c,i,k,p.p.x,p.q.x,p.q.w,v.x,w.x);
        }
    }
    j->release();b->release();a->release();scene->release();
}
// Probe signed poses, both sides of the hard limit and mass scaling independently
// of integration. The SDK and the external module never share a process.
void raw(PxPhysics& px) {
    auto* a=actor(px,1,0,0);
    auto* b=actor(px,1,0,0);
    for (int i=0;i<=int(SplitSwing);++i) {
        auto* j=PxD6JointCreate(px,a,PxTransform(PxIdentity),b,PxTransform(PxIdentity));
        require(j);setup(*j,i<=int(LimitX)?Mode(i):Free);
        if (i==LockAll) for (int k=0;k<6;++k) j->setMotion(PxD6Axis::Enum(k),PxD6Motion::eLOCKED);
        if (i==Distance) {
            for (int k=0;k<3;++k) j->setMotion(PxD6Axis::Enum(k),PxD6Motion::eLIMITED);
            j->setDistanceLimit(PxJointLinearLimit(.0625f));
        }
        if (i==TwistRange) {
            j->setMotion(PxD6Axis::eTWIST,PxD6Motion::eLIMITED);
            j->setTwistLimit(PxJointAngularLimitPair(-.25f,.25f));
        }
        if (i==Cone || i==Pyramid) {
            j->setMotion(PxD6Axis::eSWING1,PxD6Motion::eLIMITED);
            j->setMotion(PxD6Axis::eSWING2,PxD6Motion::eLIMITED);
            if (i==Cone) j->setSwingLimit(PxJointLimitCone(.3125f,.375f));
            else j->setPyramidSwingLimit(PxJointLimitPyramid(-.25f,.25f,-.375f,.375f));
        }
        if (i==SplitSwing) {
            j->setAngularDriveConfig(PxD6AngularDriveConfig::eSWING_TWIST);
            j->setDrive(PxD6Drive::eSWING1,PxD6JointDrive(8,4,16,true));
            j->setDrive(PxD6Drive::eSWING2,PxD6JointDrive(5,3,8,false));
            j->setDriveVelocity(PxVec3(0),PxVec3(0,2,-1));
        }
        if (i==SwingDrive || i==SlerpDrive) {
            j->setDrive(i==SwingDrive?PxD6Drive::eSWING:PxD6Drive::eSLERP,PxD6JointDrive(8,4,16,true));
            j->setDriveVelocity(PxVec3(0),PxVec3(0,2,-1));
        }
        j->setInvMassScale0(.5f);j->setInvMassScale1(2.f);
        j->setInvInertiaScale0(.25f);j->setInvInertiaScale1(4.f);
        auto* ext=static_cast<Ext::D6Joint*>(j);
        for (int pose=-8;pose<=8;++pose) {
            Px1DConstraint rows[20]={};
            for (auto& r:rows) {r.minImpulse=-PX_MAX_F32;r.maxImpulse=PX_MAX_F32;}
            PxVec3p off,ca,cb;
            PxConstraintInvMassScale s;
            auto n=ext->getPrep()(rows,off,20,s,ext->prepareData(),PxTransform(PxIdentity),
                PxTransform(PxVec3(pose/64.f,.03125f,0),PxQuat(pose/16.f,swingPose(i)?PxVec3(0,1,0):PxVec3(1,0,0))),false,ca,cb);
            header(i,pose,n,s.linear0,s.angular0,s.linear1,s.angular1,ca,cb,off);
            for (PxU32 k=0;k<n;++k) {
                const auto& r=rows[k];
                row(i,pose,k,r.linear0,r.angular0,r.linear1,r.angular1,r.geometricError,
                    r.velocityTarget,r.minImpulse,r.maxImpulse,r.flags,r.solveHint,
                    (r.flags&1)?r.mods.spring.stiffness:0,(r.flags&1)?r.mods.spring.damping:0);
            }
        }
        j->release();
    }
    b->release();a->release();
}
}
int main(int argc,char**) try {
    PxDefaultAllocator mem;
    Errors errors;
    auto* f=PxCreateFoundation(PX_PHYSICS_VERSION,mem,errors);
    require(f);
    auto* px=PxCreatePhysics(PX_PHYSICS_VERSION,*f,PxTolerancesScale());
    require(px && PxInitExtensions(*px,nullptr));
    auto* cpu=PxDefaultCpuDispatcherCreate(1);
    require(cpu);
    if (argc>1) raw(*px);
    else for (const auto& c:cases) {run(*px,*cpu,c,false);run(*px,*cpu,c,true);}
    cpu->release();PxCloseExtensions();px->release();f->release();
    require(!errors.count);
    return 0;
} catch(const std::exception& e) {
    std::fprintf(stderr,"%s\n",e.what());return 1;
}
