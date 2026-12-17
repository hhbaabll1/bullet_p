// Keep the original world running while a second world resumes from disk.
#include <d6adapter/checkpoint.hpp>
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h>
#include <cmath>
#include <fstream>
#include <iterator>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>
#include <unistd.h>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"%s:%d ",__func__,__LINE__); throw std::runtime_error(#x); } } while (0)
#include "coupling_config.hpp"

namespace {
using d6::Backend;
using d6::Checkpoint;
using d6::Joint;
using Link=btPhysXCouplingConstraint;
using Bindings=std::vector<d6::BodyBinding>;
const btScalar dt=btScalar(1)/128;
const btVector3 X(1,0,0),zero(0,0,0);
// Matching low words expose accidental truncation of stable IDs.
const uint64_t leftId=(1ULL<<33)+701,rightId=(1ULL<<34)+701;
const uint64_t bodyA=(1ULL<<33)+901,bodyB=(1ULL<<34)+901;

struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broad;
    btSphereShape shape{btScalar(.1)};
    btRigidBody a{1,nullptr,&shape,btVector3(1,1,1)},b{1,nullptr,&shape,btVector3(1,1,1)};
    btRigidBody spare{1,nullptr,&shape,btVector3(1,1,1)};
    d6::World world{&dispatcher,&broad,&config};
    Scene() {
        world.setGravity(zero);
        world.setTgsIterations(8,2);
        world.getSolverInfo().m_numIterations=16;
        for (auto* p:{&a,&b}) {
            p->setActivationState(DISABLE_DEACTIVATION);
            world.addRigidBody(p,1,0);
        }
    }
    ~Scene() {
        world.removeRigidBody(&b);
        world.removeRigidBody(&a);
    }
};

struct Registration {
    d6::World& world;
    Link& link;
    Registration(d6::World& w,Link& c):world(w),link(c) { world.addConstraint(&link,true); }
    ~Registration() { world.removeConstraint(&link); }
};

btConstraintSolverBackend host(Backend mode) {
    return mode==Backend::PGS?BT_CONSTRAINT_BACKEND_BULLET:BT_CONSTRAINT_BACKEND_PHYSX_TGS;
}

std::vector<unsigned char> phase(const Link& link) {
    btAlignedObjectArray<unsigned char> data;
    CHECK(link.saveCouplingPhase(data).isOk() && data.size()>0);
    return std::vector<unsigned char>(&data[0],&data[0]+data.size());
}

btScalar error(Link& link) {
    btPhysXTgsJointRows rows;
    CHECK(link.getPhysXTgsJointRows(rows) && rows.m_rows.size()==1);
    return rows.m_rows[0].m_geometricError;
}

btScalar principal(const btRigidBody& body) {
    const auto& m=body.getCenterOfMassTransform().getBasis();
    return std::atan2(m[2][1],m[1][1]);
}

void compare(const btRigidBody& a,const btRigidBody& b) {
    const auto& x=a.getCenterOfMassTransform();
    const auto& y=b.getCenterOfMassTransform();
    CHECK((x.getOrigin()-y.getOrigin()).length()<btScalar(2e-5));
    for (int i=0;i<3;++i) CHECK((x.getBasis()[i]-y.getBasis()[i]).length()<btScalar(2e-5));
    CHECK((a.getLinearVelocity()-b.getLinearVelocity()).length()<btScalar(2e-4));
    CHECK((a.getAngularVelocity()-b.getAngularVelocity()).length()<btScalar(2e-4));
}

// The outer CRC is deliberately correct. Failure must occur after the two
// referenced D6 objects have been created, inside the host phase reader.
void damagedPhase(const std::string& path,const std::vector<unsigned char>& tail) {
    std::ifstream in(path,std::ios::binary);
    std::vector<unsigned char> buf((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
    CHECK(buf.size()>72+tail.size() && std::equal(tail.begin(),tail.end(),buf.end()-tail.size()));
    buf[buf.size()-tail.size()]^=1;
    uint32_t crc=~uint32_t(0);
    for (size_t i=72;i<buf.size();++i) {
        crc^=buf[i];
        for (int k=0;k<8;++k) crc=(crc>>1)^((crc&1)?0xedb88320u:0u);
    }
    crc=~crc;
    for (int i=0;i<4;++i) buf[68+i]=static_cast<unsigned char>(crc>>(8*i));
    std::ofstream bad(path+".invalid",std::ios::binary);
    bad.write(reinterpret_cast<const char*>(buf.data()),buf.size());
    bad.close();
    CHECK(bad.good());
}

struct Pair {
    Scene& s;
    Joint& left;
    Joint& right;
    Link& link;
    btPoint2PointConstraint* extra;
    void verify(Backend mode) const {
        auto* a=left.coordinate();
        auto* b=right.coordinate();
        CHECK(a && b && a!=b && s.world.getNumConstraints()==3+int(extra!=nullptr));
        if (extra) CHECK(s.world.getConstraint(1)==extra && s.world.getConstraintBackend(extra)==host(Backend::PGS));
        CHECK(link.getReference(0)==a && link.getReference(1)==b && link.getRatio()==2);
        CHECK(&a->getRigidBodyB()==&s.a && &b->getRigidBodyB()==&s.b);
        CHECK(&link.getRigidBodyA()==&s.a && &link.getRigidBodyB()==&s.b);
        CHECK(s.world.getConstraintBackend(a)==host(mode) && s.world.getConstraintBackend(b)==host(mode));
        CHECK(s.world.getConstraintBackend(&link)==host(mode));
        d6::JointInfo i,j;
        CHECK(left.info(i)==D6_OK && right.info(j)==D6_OK && i.id==leftId && j.id==rightId);
        CHECK(i.backend==mode && j.backend==mode);
    }
    void select(Backend mode) {
        const auto before=phase(link);
        auto* a=left.coordinate();
        auto* b=right.coordinate();
        CHECK(left.setBackend(mode)==D6_OK && right.setBackend(mode)==D6_OK);
        CHECK(s.world.setConstraintBackend(&link,host(mode)).isOk());
        verify(mode);
        CHECK(left.coordinate()==a && right.coordinate()==b && before==phase(link));
    }
    void step(Backend mode) {
        auto& w=s.world;
        CHECK(w.stepSimulation(dt,1,dt)==1 && w.lastStatus()==D6_OK && w.getTgsStatus().isOk());
        verify(mode);
        CHECK(link.getStatus().isOk() && !link.isPhysXBroken());
        CHECK(w.getTgsPreparedRowCount()==(mode==Backend::TGS?12:0));
        if (mode==Backend::TGS) CHECK(w.getBulletPreparedJointRowCount()==(extra?3:0));
        d6::JointInfo i,j;
        CHECK(left.info(i)==D6_OK && right.info(j)==D6_OK && i.feedbackValid && j.feedbackValid);
        CHECK(btFabs(i.torqueB.x())>btScalar(1e-4));
    }
};

void exercise(const d6::Session& session,bool rack,Backend start,int sign,const char* prefix) {
    std::string path=std::string(prefix)+".XXXXXX";
    const int fd=mkstemp(&path[0]);
    CHECK(fd>=0 && close(fd)==0);
    Scene src,dst;
    const Bindings input={{bodyA,&src.a},{bodyB,&src.b}},output={{bodyB,&dst.b},{bodyA,&dst.a}};
    auto p=coupling_config::configure(session,d6::Axis::Twist,true);
    const auto q=coupling_config::configure(session,rack?d6::Axis::X:d6::Axis::Twist,false);
    CHECK(p.setDrive(d6::Drive::Twist,{0,16,4,0,1})==D6_OK);
    CHECK(p.setTarget(d6::identityPose(),{0,0,0},{20.f*sign,0,0})==D6_OK);
    Joint first,second;
    CHECK(first.createReferenced(session,src.world,leftId,nullptr,&src.a,p,start)==D6_OK);
    btPoint2PointConstraint extra(src.a,zero),other(dst.a,zero);
    const int native=sign<0;
    if (native) {
        CHECK(d6::addBulletPGS(src.world,extra,false)==D6_OK);
        CHECK(d6::addBulletPGS(dst.world,other,false)==D6_OK);
    }
    CHECK(second.createReferenced(session,src.world,rightId,nullptr,&src.b,q,start)==D6_OK);
    const auto id=btTransform::getIdentity();
    btPhysXGearConstraint gear(src.a,src.b,id,id);
    btPhysXRackAndPinionConstraint pinion(src.a,src.b,id,id);
    Link& link=rack?static_cast<Link&>(pinion):gear;
    CHECK(link.setRatio(2).isOk());
    auto bind=[&](btTypedConstraint* a,btTypedConstraint* b,uint64_t i,uint64_t j) {
        CHECK((rack?pinion.setJoints(a,b,i,j):gear.setHinges(a,b,i,j)).isOk());
    };
    auto* a=first.coordinate();
    auto* b=second.coordinate();
    CHECK(a && b);
    btScalar gap=0;
    {
        bind(a,b,leftId,rightId);
        Registration registration(src.world,link);
        CHECK(src.world.setConstraintBackend(&link,host(start)).isOk());
        Pair original{src,first,second,link,native?&extra:nullptr};
        original.verify(start);
        // The host accepts borrowed references without IDs, and even a single
        // reference. Neither is sufficient for an independent file restore.
        bind(a,b,0,0);
        CHECK(Checkpoint::save(path.c_str(),src.world,input)!=D6_OK);
        bind(a,b,rightId,leftId);
        CHECK(Checkpoint::save(path.c_str(),src.world,input)!=D6_OK);
        bind(a,nullptr,leftId,0);
        CHECK(Checkpoint::save(path.c_str(),src.world,input)!=D6_OK);
        bind(a,b,leftId,rightId);

        // Start on the exact velocity ratio, cross the principal angle cut in
        // actual simulation, then retain a signed, unsolved phase disturbance.
        src.a.setAngularVelocity(X*(10*sign));
        if (rack) src.b.setLinearVelocity(X*(5*sign));
        else src.b.setAngularVelocity(X*(-20*sign));
        bool crossed=false;
        for (int i=0;i<48;++i) {
            const auto previous=principal(src.a);
            original.step(start);
            crossed|=(previous-principal(src.a))*sign>SIMD_PI;
        }
        CHECK(crossed);
        const auto before=error(link);
        const btScalar kick=btScalar(sign)/32;
        if (rack) src.b.setCenterOfMassPose(src.b.getCenterOfMassPosition()-X*(kick/2),src.b.getCenterOfMassRotation());
        else src.b.setCenterOfMassPose(zero,btQuaternion(X,kick)*src.b.getCenterOfMassRotation());
        gap=error(link);
        CHECK(btFabs(gap-before-kick)<btScalar(2e-5) && gap*sign>btScalar(.02));
        const auto saved=phase(link);
        CHECK(Checkpoint::save(path.c_str(),src.world,input)==D6_OK && saved==phase(link));

        Checkpoint restored;
        CHECK(restored.restore(path.c_str(),session,dst.world,{{bodyA,&dst.a}})!=D6_OK);
        CHECK(dst.world.getNumConstraints()==native && !restored.find(leftId));
        damagedPhase(path,saved);
        dst.a.setLinearVelocity(X*7);
        dst.b.forceActivationState(ISLAND_SLEEPING);
        const int refs=dst.a.getNumConstraintRefs();
        CHECK(restored.restore((path+".invalid").c_str(),session,dst.world,output)==D6_INVALID);
        CHECK(!restored.size() && !restored.couplingCount() && dst.world.getNumConstraints()==native);
        CHECK(dst.a.getLinearVelocity()==X*7 && dst.a.getNumConstraintRefs()==refs);
        CHECK(dst.a.getCenterOfMassTransform()==btTransform::getIdentity());
        CHECK(dst.b.getActivationState()==ISLAND_SLEEPING && dst.b.getNumConstraintRefs()==0);
        if (native) CHECK(dst.world.getConstraint(0)==&other);
        CHECK(restored.restore(path.c_str(),session,dst.world,output)==D6_OK);
        CHECK(restored.size()==2 && restored.couplingCount()==1);
        auto* left=restored.find(leftId);
        auto* right=restored.find(rightId);
        auto* copy=restored.coupling(0);
        CHECK(left && right && copy && copy!=&link && copy->getConstraintType()==link.getConstraintType());
        CHECK(!restored.coupling(1) && !restored.find(701));
        Pair resumed{dst,*left,*right,*copy,native?&other:nullptr};
        resumed.verify(start);
        auto* x=left->coordinate();
        auto* y=right->coordinate();
        CHECK(x!=a && x!=b && y!=a && y!=b);
        CHECK(saved==phase(*copy));
        compare(src.a,dst.a);
        compare(src.b,dst.b);
        CHECK(left->destroy()==D6_BUSY && right->destroy()==D6_BUSY);
        dst.world.addRigidBody(&dst.spare,1,0);
        CHECK(left->rebind(nullptr,&dst.spare)!=D6_OK && right->rebind(nullptr,&dst.spare)!=D6_OK);
        dst.world.removeRigidBody(&dst.spare);
        resumed.verify(start);
        CHECK(left->coordinate()==x && right->coordinate()==y && saved==phase(*copy));
        CHECK(btFabs(error(*copy)-gap)<btScalar(2e-5));

        Backend mode=start;
        btScalar peakImpulse=0;
        for (int i=0;i<24;++i) {
            if (i==8 || i==16) {
                mode=mode==Backend::TGS?Backend::PGS:Backend::TGS;
                original.select(mode);
                resumed.select(mode);
            }
            original.step(mode);
            resumed.step(mode);
            compare(src.a,dst.a);
            compare(src.b,dst.b);
            const auto j=link.getPhysXTgsFeedback().m_angularImpulse.x();
            peakImpulse=btMax(peakImpulse,btFabs(j));
            CHECK(btFabs(j-copy->getPhysXTgsFeedback().m_angularImpulse.x())<btScalar(2e-4));
            CHECK(btFabs(error(link)-error(*copy))<btScalar(2e-5));
        }
        CHECK(peakImpulse>btScalar(1e-4) && btFabs(error(*copy))<btScalar(.002));
        CHECK(restored.clear()==D6_OK && dst.world.getNumConstraints()==native);
        if (native) {
            CHECK(dst.world.getConstraint(0)==&other);
            dst.world.removeConstraint(&other);
        }
        CHECK(restored.size()==0 && restored.couplingCount()==0);
        CHECK(!restored.find(leftId) && !restored.find(rightId) && !restored.coupling(0));
        CHECK(first.destroy()==D6_BUSY && second.destroy()==D6_BUSY);
    }
    if (native) src.world.removeConstraint(&extra);
    bind(nullptr,nullptr,0,0);
    CHECK(second.destroy()==D6_OK && first.destroy()==D6_OK && src.world.getNumConstraints()==0);
    std::printf("restore_coupling %s start=%s sign=%d gap=%.8g replay=24 switches=2 rollback=1 native=%d PASS file=%s\n",
                rack?"RackAndPinion":"Gear",start==Backend::PGS?"PGS":"TGS",sign,double(gap),native,path.c_str());
}
}

int main(int argc,char** argv) try {
    if (argc!=4 || (std::strcmp(argv[2],"Gear") && std::strcmp(argv[2],"Rack"))) {
        std::fprintf(stderr,"Usage: restore_coupling /absolute/plugin.so Gear|Rack result-prefix\n");
        return 2;
    }
    d6::Module module;
    d6::Session session;
    CHECK(module.open(argv[1])==D6_OK && module.acquire(session)==D6_OK);
    for (auto mode:{Backend::PGS,Backend::TGS})
        for (int sign:{1,-1}) exercise(session,!std::strcmp(argv[2],"Rack"),mode,sign,argv[3]);
    session.reset();
    CHECK(module.close()==D6_OK);
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"%s\n",e.what());
    return 1;
}
