// Standalone source-only process. No host Bullet, D6Adapter or plugin.
// The original exposes revisions and source rows, no parameter getter.
// Match PGSParameterNormalizationTest's independent normalization witness.
#include "btPhysXD6DriveConstraint.h"
#include "btPhysXTwoPhase.h"
#include "btBulletDynamicsCommon.h"
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {
using namespace physx;
namespace px=physxbridge;
using Joint=btPhysXD6DriveConstraint;
struct Record { uint32_t slot,accepted;float raw[4],normalized[3][4]; };
using Words=std::array<uint32_t,22>;
static_assert(sizeof(Words)==88,"oracle row layout");
static_assert(sizeof(Record)==72 && sizeof(btScalar)==4,"expected FP32 original");
void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
float word(uint32_t value){float x;std::memcpy(&x,&value,sizeof x);return x;}
void writeQuat(float (&v)[4],const PxQuat& q){v[0]=q.x;v[1]=q.y;v[2]=q.z;v[3]=q.w;}
PxQuat& field(px::D6Drive& d,unsigned slot){
    return slot==0?d.frame0.q:slot==1?d.frame1.q:d.angularTarget;
}
px::D6Drive witness(px::D6Drive d){
    // A linear-only drive cannot observe angularTarget or the second orientation.
    d.angularConfig=px::AngularDriveConfig::SwingTwist;
    d.twistDrive.stiffness=30;d.twistDrive.damping=4;d.twistDrive.outputForce=true;
    return d;
}
bool equal(const Px1DConstraint& a,const Px1DConstraint& b){
    const float x[]={a.linear0.x,a.linear0.y,a.linear0.z,a.linear1.x,a.linear1.y,a.linear1.z,
        a.angular0.x,a.angular0.y,a.angular0.z,a.angular1.x,a.angular1.y,a.angular1.z,
        a.minImpulse,a.maxImpulse,a.geometricError,a.velocityTarget};
    const float y[]={b.linear0.x,b.linear0.y,b.linear0.z,b.linear1.x,b.linear1.y,b.linear1.z,
        b.angular0.x,b.angular0.y,b.angular0.z,b.angular1.x,b.angular1.y,b.angular1.z,
        b.minImpulse,b.maxImpulse,b.geometricError,b.velocityTarget};
    return !std::memcmp(x,y,sizeof x) && !std::memcmp(&a.mods,&b.mods,sizeof a.mods)
        && a.flags==b.flags && a.solveHint==b.solveHint;
}
bool submit(Joint& j,const px::D6Drive& p){
    const auto rev=j.getParameterRevision();
    bool accepted=true;
    try {j.setParameters(p);}catch(const std::invalid_argument&){accepted=false;}
    check(j.getParameterRevision()==rev+unsigned(accepted),"setter revision");
    return accepted;
}
bool matches(Joint& j,const px::D6Drive& expected){
    px::D6DriveRows ref{};
    const PxTransform identity(PxIdentity);
    check(px::prepareD6Drive(expected,identity,identity,ref),"canonical prep");
    const auto& actual=j.getSourceRows();
    if(actual.count!=ref.count || actual.driving!=ref.driving || actual.locked!=ref.locked ||
       actual.limited!=ref.limited)return false;
    for(int i=0;i<ref.count;i++){
        if(actual.ids[i].axis!=ref.ids[i].axis || actual.ids[i].kind!=ref.ids[i].kind ||
           !equal(actual.rows[i],ref.rows[i]))return false;
    }
    return true;
}
Words actualRow(Joint& motor){
    const auto& rows=motor.getSourceRows();
    check(rows.count==1,"one linear motor row");
    const auto& r=rows.rows[0];
    Words words={uint32_t(rows.ids[0].kind),uint32_t(rows.ids[0].axis),r.flags,r.solveHint};
    const float data[]={r.linear0.x,r.linear0.y,r.linear0.z,r.angular0.x,r.angular0.y,r.angular0.z,
        r.linear1.x,r.linear1.y,r.linear1.z,r.angular1.x,r.angular1.y,r.angular1.z,
        r.geometricError,r.velocityTarget,r.minImpulse,r.maxImpulse};
    std::memcpy(words.data()+4,data,sizeof data);
    std::memcpy(words.data()+20,&r.mods,8);
    return words;
}
}
int main(int argc,char** argv) try {
    check(argc==3,"usage: setter_oracle rows.bin orientations.bin");
    px::TwoPhaseContext context;
    btSphereShape sphere(.5f);
    btRigidBody a(1,nullptr,&sphere,btVector3(1,1,1)),b(1,nullptr,&sphere,btVector3(1,1,1));
    px::D6Drive base;
    auto& x=base.axes[0];
    x.driveDamping=128;x.forceLimit=8;x.driveOutputForce=true;x.targetVelocity=8;
    Joint motor(context,a,b,base),angle(context,a,b,witness(base));
    const auto u=PxQuat(.2f,.3f,.4f,.5f).getNormalized();
    const auto scale=[&](float s){return PxQuat(u.x*s,u.y*s,u.z*s,u.w*s);};
    // The upstream witness distinguishes one normalization from two.
    const PxQuat cadence(word(0x3f13cd32u),word(0x3f13cd3au),0,word(0x3f13cd33u));
    const PxQuat values[]={
        PxQuat(PxIdentity),u,-u,scale(.9995f),scale(1.0005f),PxQuat(0,0,0,.995f),
        PxQuat(0,0,0,1.005f),scale(-.995f),scale(1.005f),cadence,
        PxQuat(0,0,0,0),PxQuat(0,0,0,.98f),PxQuat(0,0,0,1.02f),
        PxQuat(std::numeric_limits<float>::quiet_NaN(),0,0,1),
        PxQuat(0,std::numeric_limits<float>::infinity(),0,1)
    };
    std::vector<Record> records;
    std::vector<Words> rows;
    auto last=base;
    unsigned accepted=0,detected=0;
    for(unsigned slot=0;slot<3;++slot)for(const auto& q:values){
        auto p=base;field(p,slot)=q;
        const bool ok=submit(motor,p);
        check(ok==submit(angle,witness(p)) && ok==q.isSane(),"object admission");
        if(ok){
            ++accepted;
            last=p;
            last.frame0=p.frame0.getNormalized();last.frame1=p.frame1.getNormalized();
            last.angularTarget=p.angularTarget.getNormalized();
        }
        motor.buildJacobian();angle.buildJacobian();
        check(matches(motor,last) && matches(angle,witness(last)),"source row mismatch");
        rows.push_back(actualRow(motor));
        if(ok && &q==&values[9]){
            auto twice=last;field(twice,slot)=field(last,slot).getNormalized();
            if(!matches(angle,witness(twice)))++detected;
        }
        Record record{};
        record.slot=slot;record.accepted=ok;writeQuat(record.raw,q);
        for(unsigned i=0;i<3;i++)writeQuat(record.normalized[i],field(last,i));
        records.push_back(record);
    }
    check(records.size()==45 && accepted==30 && detected==3,"coverage");
    {
        auto* out=std::fopen(argv[1],"wbx");
        check(out!=nullptr,"open row file");
        const auto n=std::fwrite(rows.data(),sizeof(Words),rows.size(),out);
        check(std::fclose(out)==0 && n==rows.size(),"row file");
    }
    {
        // Real object pose path including matrix extraction and sign choice.
        auto* poses=std::fopen(argv[2],"wbx");
        check(poses!=nullptr,"open signed pose file");
        auto params=base;
        params.useExtendedLimits=true;params.angularLimited=1;
        params.twistLower=-6;params.twistUpper=6;
        motor.setParameters(params);
        motor.setQuaternionState({PxQuat(PxIdentity),PxQuat(PxIdentity)});
        for (int degree:{120,170,190,270,310}){
            float half=float(degree)*float(SIMD_PI)/360;
            const btQuaternion qa(std::sin(half),0,0,std::cos(half));
            const btQuaternion qb(-std::sin(half),0,0,std::cos(half));
            a.setCenterOfMassTransform(btTransform(qa,btVector3(0,0,0)));
            b.setCenterOfMassTransform(btTransform(qb,btVector3(0,0,0)));
            const auto signedQ=motor.getQuaternionState();
            float sample[2][4];
            writeQuat(sample[0],signedQ.body0);writeQuat(sample[1],signedQ.body1);
            check(std::fwrite(sample,sizeof sample,1,poses)==1,"write pair");
            motor.buildJacobian();
            if(degree==170){
                half=15.f*float(SIMD_PI)/360;
                params.frame1.q=PxQuat(std::sin(half),0,0,std::cos(half));
                motor.setParameters(params);
            }
        }
        check(std::fclose(poses)==0,"close pair");
    }
    check(std::fwrite(records.data(),sizeof(Record),records.size(),stdout)==records.size() &&
          std::fflush(stdout)==0,"output");
    std::fprintf(stderr,"PASS setters records=%zu accepted=%u rejected=%zu double_normalization_detected=%u\n",
                 records.size(),accepted,records.size()-accepted,detected);
    return 0;
} catch(const std::exception& e){std::fprintf(stderr,"setter oracle: %s\n",e.what());return 1;}
