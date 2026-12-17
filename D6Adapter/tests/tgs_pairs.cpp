#include "tgs_common.hpp"
#include "tgs_contact.hpp"
#include "tgs_ordinary.hpp"
#include "tgs_coupling.hpp"
#include <cstring>

namespace tgs {
Run current;
Inputs si;
#ifdef D6_OBSERVE_TGS
// Contaminate a disposable world on purpose. These three controls do not
// contribute to the TGS totals. The original solver must still run.
void control(int mode,const d6::Session& session) {
    btSphereShape sphere(.5f);
    btStaticPlaneShape plane(Y,0);
    btRigidBody a(1,nullptr,&sphere,btVector3(1,1,1)),b(1,nullptr,&sphere,btVector3(1,1,1));
    btRigidBody ground(0,nullptr,&plane,zero);
    btPoint2PointConstraint point(a,b,zero,zero);
    Scene scene(false,false);
    auto& w=scene.w;
    w.addRigidBody(&a);
    if (mode==1) w.addRigidBody(&b,1,0);
    if (mode==2) {
        a.setCenterOfMassPose(Y*btScalar(.5),btQuaternion::getIdentity());
        w.addRigidBody(&ground);
    }
    d6::Parameters p;
    CHECK(d6::Parameters::defaults(session,p)==D6_OK);
    CHECK(p.setDrive(d6::Drive::Y,{0,128,16,0,1})==D6_OK);
    CHECK(p.setTarget(d6::identityPose(),{0,-2,0},{0,0,0})==D6_OK);
    d6::Joint joint;
    scene.attach(joint,session,601,nullptr,&a,p);
    CHECK(d6::addPhysXTGS(w,point,true)==D6_UNSUPPORTED);
    if (mode==0) CHECK(joint.setBackend(d6::Backend::PGS)==D6_OK);
    if (mode==1) CHECK(d6::addBulletPGS(w,point,true)==D6_OK);
    si=Inputs();
    CHECK(w.stepSimulation(dt,0)==1 && w.getTgsStatus().isOk());
    std::printf("control mode=%d groups=%d joints=%d contacts=%d bulletJointRows=%d bulletContactRows=%d interleaved=%d\n",
        mode,si.groups,si.joints,si.contacts,w.getBulletPreparedJointRowCount(),w.getBulletPreparedContactRowCount(),
        w.getInterleavedIterationCount());
    CHECK(!scene.onlyTgs());
    if (!mode) CHECK(si.groups>0);
    if (mode==1) CHECK(si.joints==1 && w.getBulletPreparedJointRowCount()==3);
    if (mode==2) CHECK(si.contacts==1 && w.getBulletPreparedContactRowCount()>0);
    if (mode) CHECK(w.getTgsPreparedRowCount()==1 && w.getInterleavedIterationCount()>0);
    if (mode==1) w.removeConstraint(&point);
    CHECK(joint.destroy()==D6_OK);
    if (mode==2) w.removeRigidBody(&ground);
    if (mode==1) w.removeRigidBody(&b);
    w.removeRigidBody(&a);
}
#endif
void exercise(const d6::Session& session,int i,const char* mode) {
    for (bool typed:{false,true}) for (bool nativeFloat:{false,true}) {
        current.name=mode;
        current.steps=0;
        if (i==8) contact(session,typed,nativeFloat);
        else if (i>=6) coupling(session,typed,nativeFloat,i==7);
        else ordinary::exercise(session,i,typed,nativeFloat);
        CHECK(current.steps>0);
        std::printf("tgs_pass %s %s %s steps=%u\n",mode,typed?"referenced":"connector",
                    nativeFloat?"native":"host",current.steps);
    }
}
}

int main(int argc,char** argv) try {
    if (argc<3 || argc>4) return 2;
    if (argc==4) {
        if (std::strcmp(argv[3],"--trace")!=0) return 2;
        tgs::current.trace=true;
    }
    d6::Module module;
    d6::Session session;
    CHECK(module.open(argv[1])==D6_OK && module.acquire(session)==D6_OK);
    bool ran=false;
#ifdef D6_OBSERVE_TGS
    if (std::strcmp(argv[2],"negative")==0) {
        for (int i=0;i<3;++i) tgs::control(i,session);
        ran=true;
    }
#endif
    const char* names[]={"Distance","Fixed","Revolute","Prismatic","Spherical","BuiltinD6",
                         "Gear","RackAndPinion","ContactFriction"};
    for (int i=0;i<9;++i) if (!std::strcmp(argv[2],names[i]) || !std::strcmp(argv[2],"all")) {
        tgs::exercise(session,i,names[i]);
        ran=true;
    }
    session.reset();
    CHECK(ran && module.close()==D6_OK);
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr,"TGS validation failed for %s step %u: %s\n",
        tgs::current.name?tgs::current.name:"control",tgs::current.steps,e.what());
    return 1;
}
