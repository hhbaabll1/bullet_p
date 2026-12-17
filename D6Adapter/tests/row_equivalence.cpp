// This executable has its own reference implementation, provided by the
// original standalone target or by the unchanged upstream translation units.
// It never includes src/prep.cpp, adapter code, Bullet or their private helpers.
#include "corpus.hpp"
#include "PhysXD6DrivePrep.h"
#include "foundation/PxSIMDHelpers.h"
#include <array>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <fstream>
#include <set>
#include <stdexcept>

namespace {
using namespace physx;
namespace px=physxbridge;
using std::string;
static_assert(sizeof(float)==4 && sizeof(D6InputV1)==592 && sizeof(D6BatchV1)==1836,"unexpected ABI");
void require(bool ok,const string& msg) { if (!ok) throw std::runtime_error(msg); }

PxVec3 point(D6Vec3 a) { return PxVec3(a.x,a.y,a.z); }
PxQuat rotation(D6Quat a) { return PxQuat(a.x,a.y,a.z,a.w); }
PxTransform pose(D6Pose t) { return PxTransform(point(t.p),rotation(t.q)); }
px::AngularLimit limit(D6Limit x) {
    px::AngularLimit out;
    out.restitution=x.restitution; out.bounceThreshold=x.bounce_threshold;
    out.damping=x.damping; out.stiffness=x.stiffness;
    return out;
}
px::AngularDrive motor(D6Drive x) {
    px::AngularDrive out;
    out.acceleration=x.acceleration!=0; out.outputForce=x.output_force!=0;
    out.forceLimit=x.force_limit; out.damping=x.damping; out.stiffness=x.stiffness;
    return out;
}
// Independent translation for the reference. Use named enums, not ABI casts.
px::D6Drive native(const D6DescV1& d) {
    const px::LinearMotion motion[]={px::LinearMotion::Free,px::LinearMotion::Limited,px::LinearMotion::Locked};
    const px::AngularDriveConfig mode[]={px::AngularDriveConfig::Legacy,px::AngularDriveConfig::SwingTwist,
                                         px::AngularDriveConfig::Slerp};
    const px::PreprocessMode prep[]={px::PreprocessMode::Legacy,px::PreprocessMode::SortOnly,
                                      px::PreprocessMode::HardOrthogonalize,px::PreprocessMode::ImprovedSlerp};
    require(d.angular_config<3 && d.preprocessing<4,"bad input enum");
    px::D6Drive p;
    p.angularConfig=mode[d.angular_config]; p.preprocessing=prep[d.preprocessing];
    p.allowSmallScaledResponse=d.allow_small_scaled_response!=0;
    p.allowSmallSpringCoefficients=d.allow_small_spring!=0;
    p.omitSatisfiedZeroEqualities=d.omit_zero_equalities!=0;
    p.allowPreprocessedPairReduction=d.allow_pair_reduction!=0;
    p.massScale.angular0=d.mass_scale.angular0; p.massScale.angular1=d.mass_scale.angular1;
    p.massScale.linear0=d.mass_scale.linear0; p.massScale.linear1=d.mass_scale.linear1;
    p.limitsAreForces=d.limits_are_forces!=0; p.useExtendedLimits=d.extended_limits!=0;
    p.frame0=pose(d.frame[0]); p.frame1=pose(d.frame[1]);
    p.angularLocked=d.angular_locked; p.angularLimited=d.angular_limited;
    p.angularVelocity=point(d.angular_velocity); p.angularTarget=rotation(d.angular_target);
    p.swing1Drive=motor(d.swing1); p.swing2Drive=motor(d.swing2);
    p.twistDrive=motor(d.twist); p.slerpDrive=motor(d.slerp); p.swingDrive=motor(d.swing);
    p.twistLimit=limit(d.twist_limit); p.twistUpper=d.twist_upper; p.twistLower=d.twist_lower;
    p.swingLimit=limit(d.swing_limit); p.coneEnabled=d.cone_enabled!=0;
    p.swingZ=d.swing_z; p.swingY=d.swing_y;
    p.pyramidLimit=limit(d.pyramid_limit); p.pyramidEnabled=d.pyramid_enabled!=0;
    p.pyramidYLower=d.pyramid_y_lower; p.pyramidZLower=d.pyramid_z_lower;
    p.pyramidYUpper=d.pyramid_y_upper; p.pyramidZUpper=d.pyramid_z_upper;
    p.distanceEnabled=d.distance_enabled!=0; p.distanceLimit=limit(d.distance_limit);
    p.distance=d.distance; p.toleranceLength=d.tolerance_length;
    p.linearIntervalsEnabled=d.linear_intervals_enabled!=0;
    for (int i=0;i<3;++i) {
        const auto& x=d.axis[i]; auto& a=p.axes[i];
        require(x.motion<3,"bad linear motion");
        a.motion=motion[x.motion]; a.lower=x.lower; a.upper=x.upper;
        a.restitution=x.limit.restitution; a.bounceThreshold=x.limit.bounce_threshold;
        a.limitStiffness=x.limit.stiffness; a.limitDamping=x.limit.damping;
        a.targetVelocity=x.target_velocity; a.targetPosition=x.target_position;
        a.acceleration=x.drive.acceleration!=0; a.driveOutputForce=x.drive.output_force!=0;
        a.forceLimit=x.drive.force_limit; a.driveStiffness=x.drive.stiffness; a.driveDamping=x.drive.damping;
    }
    return p;
}

// Serialize only the public fields, not Px1DConstraint::pad or object padding.
// Comparing float bits also catches a changed sign on zero.
uint32_t bits(float x) { uint32_t v; std::memcpy(&v,&x,4); return v; }
using Words=std::array<uint32_t,22>;
const char* const fields[]={"kind","axis","flags","solveHint",
    "linear0.x","linear0.y","linear0.z","angular0.x","angular0.y","angular0.z",
    "linear1.x","linear1.y","linear1.z","angular1.x","angular1.y","angular1.z",
    "geometricError","velocityTarget","minImpulse","maxImpulse","mod0","mod1"};
static_assert(sizeof(fields)/sizeof(*fields)==std::tuple_size<Words>::value,"row fields");
Words sourceWords(const px::D6DriveRows& batch,unsigned i) {
    const auto& r=batch.rows[i];
    uint32_t mods[2]; std::memcpy(mods,&r.mods,sizeof(mods));
    return {{uint32_t(batch.ids[i].kind),uint32_t(batch.ids[i].axis),r.flags,r.solveHint,
        bits(r.linear0.x),bits(r.linear0.y),bits(r.linear0.z),bits(r.angular0.x),bits(r.angular0.y),bits(r.angular0.z),
        bits(r.linear1.x),bits(r.linear1.y),bits(r.linear1.z),bits(r.angular1.x),bits(r.angular1.y),bits(r.angular1.z),
        bits(r.geometricError),bits(r.velocityTarget),bits(r.minImpulse),bits(r.maxImpulse),mods[0],mods[1]}};
}
Words externalWords(const D6RowV1& r) {
    return {{r.kind,uint32_t(r.axis),r.flags,r.solve_hint,
        bits(r.linear0.x),bits(r.linear0.y),bits(r.linear0.z),bits(r.angular0.x),bits(r.angular0.y),bits(r.angular0.z),
        bits(r.linear1.x),bits(r.linear1.y),bits(r.linear1.z),bits(r.angular1.x),bits(r.angular1.y),bits(r.angular1.z),
        bits(r.geometric_error),bits(r.velocity_target),bits(r.min_impulse),bits(r.max_impulse),bits(r.mod0),bits(r.mod1)}};
}
bool equal(PxVec3 v,D6Vec3 x) {
    return bits(v.x)==bits(x.x) && bits(v.y)==bits(x.y) && bits(v.z)==bits(x.z);
}
void checkFrame(const D6InputV1& in,const D6BatchV1& out,const string& name) {
    // These are adapter metadata. The original D6DriveRows contains no anchors.
    const auto& m=in.desc.mass_scale;
    require(std::memcmp(&m,&out.mass_scale,sizeof(m))==0,name+" inverse-mass scales");
    PxTransform32 t[2];
    for (unsigned i=0;i<2;++i) {
        PxTransform32 b(pose(in.body[i])),f(pose(in.desc.frame[i]));
        aos::transformMultiply<true,true>(t[i],b,f);
        require(equal(t[i].p,out.anchor[i]),name+" anchor "+std::to_string(i));
    }
    require(equal(t[1].p-point(in.body[0].p),out.body0_world_offset),name+" offset");
}
struct Evidence {
    std::ofstream cases,reference,actual,inputs;
    explicit Evidence(const string& folder) {
        if (folder.empty()) return;
        for (auto file:{&cases,&reference,&actual,&inputs})
            file->exceptions(std::ios::badbit|std::ios::failbit);
        cases.open(folder+"/cases.tsv");
        inputs.open(folder+"/inputs.bin",std::ios::binary);
        reference.open(folder+"/original.tsv");
        actual.open(folder+"/external.tsv");
        cases<<"name\tpath\taccepted\tstatus\tcount\tlocked\tlimited\tdriving\n";
        for (auto f:{&reference,&actual}) {
            *f<<"name\tordinal";
            for (auto field:fields) *f<<'\t'<<field;
            *f<<'\n';
        }
    }
    void finish() {
        if (!cases.is_open()) return;
        cases.close(); reference.close(); actual.close(); inputs.close();
    }
    static void line(std::ofstream& f,const string& name,unsigned i,const Words& w) {
        f<<name<<'\t'<<i<<'\t'<<w[0]<<'\t'<<int32_t(w[1])<<'\t'<<w[2]<<'\t'<<w[3];
        for (size_t k=4;k<w.size();++k) {
            char hex[9]; std::snprintf(hex,sizeof(hex),"%08x",w[k]);
            f<<'\t'<<hex;
        }
        f<<'\n';
    }
    void record(const string& name,const D6InputV1& v,const char* path,int status,const px::D6DriveRows& src) {
        if (!cases.is_open()) return;
        cases<<name<<'\t'<<path<<'\t'<<(status==D6_OK)<<'\t'<<status<<'\t'<<src.count
             <<'\t'<<src.locked<<'\t'<<src.limited<<'\t'<<src.driving<<'\n';
        inputs.write(reinterpret_cast<const char*>(&v),sizeof(v));
    }
};

struct Audit {
    D6PrepApiV1 api={};
    Evidence files;
    std::set<string> seen;
    unsigned total=0,refused=0,rows=0,zero=0,full=0,mask=0,flags=0,shortBuffers=0,live=0;
    explicit Audit(const string& folder):files(folder) {}
    void check(const string& name,const D6InputV1& v,bool expect,const D6BatchV1* captured=nullptr) {
        require(!name.empty() && seen.insert(name).second,"empty or duplicate name: "+name);
        require(v.version==D6PREP_ABI_V1 && v.size==sizeof(v),name+" version");
        const auto d=native(v.desc);
        px::D6DriveRows src={};
        const bool accepted=px::prepareD6Drive(d,pose(v.body[0]),pose(v.body[1]),src);
        require(accepted==expect,name+" unexpected original acceptance="+std::to_string(accepted));
        D6BatchV1 got;
        std::memset(&got,0xa5,sizeof(got));
        const auto untouched=got;
        int status=D6_OK;
        if (captured) { got=*captured; ++live; }
        else status=api.prepare(&v,sizeof(v),&got,sizeof(got),D6PREP_MAX_ROWS);
        ++total;
        files.record(name,v,captured?"host":"abi",status,src);
        require((status==D6_OK)==accepted,name+" interface status="+std::to_string(status));
        if (!accepted) {
            const bool badPose=name=="invalid_local_rotation" || name=="invalid_com_rotation";
            require(status==(badPose?D6_INVALID:D6_SOURCE_REJECTED),name+" wrong rejection code");
            require(!std::memcmp(&got,&untouched,sizeof(got)),name+" modified failed output");
            ++refused;
            return;
        }
        require(got.version==v.version && got.size==sizeof(got) && got.count<=D6PREP_MAX_ROWS,name+" batch ABI");
        require(got.count==unsigned(src.count),name+" count");
        require(got.locked==src.locked && got.limited==src.limited && got.driving==src.driving,name+" masks");
        checkFrame(v,got,name);
        if (!got.count) ++zero;
        if (got.count==D6PREP_MAX_ROWS) ++full;
        if (name.find("capacity_20_")==0) require(got.count==20,name+" expected full batch");
        for (unsigned i=0;i<got.count;++i) {
            const auto expected=sourceWords(src,i),observed=externalWords(got.rows[i]);
            if (files.cases.is_open()) {
                Evidence::line(files.reference,name,i,expected);
                Evidence::line(files.actual,name,i,observed);
            }
            for (size_t k=0;k<expected.size();++k) if (expected[k]!=observed[k]) {
                char detail[220];
                std::snprintf(detail,sizeof(detail)," row=%u field=%s original=0x%08x external=0x%08x",
                              i,fields[k],expected[k],observed[k]);
                throw std::runtime_error(name+detail);
            }
            require(expected[0]<=D6_ROW_DISTANCE,name+" unknown row kind");
            mask|=1u<<expected[0]; flags|=expected[2]; ++rows;
        }
        if (captured) return;
        D6BatchV1 repeat=untouched;
        require(api.prepare(&v,sizeof(v),&repeat,sizeof(repeat),got.count)==D6_OK &&
                !std::memcmp(&repeat,&got,sizeof(got)),name+" exact capacity/repeat");
        if (got.count) {
            repeat=untouched;
            require(api.prepare(&v,sizeof(v),&repeat,sizeof(repeat),got.count-1)==D6_CAPACITY &&
                    !std::memcmp(&repeat,&untouched,sizeof(repeat)),name+" insufficient capacity");
            ++shortBuffers;
        }
    }
    void pairs(const char* path,unsigned expected) {
        std::ifstream f(path,std::ios::binary);
        char magic[8];
        require(f.read(magic,8) && !std::memcmp(magic,"D6PAIR01",8),"capture format");
        const unsigned start=live;
        while (f.peek()!=std::char_traits<char>::eof()) {
            char id[64]; D6InputV1 input; D6BatchV1 batch;
            require(f.read(id,sizeof(id)) && id[63]==0 && f.read(reinterpret_cast<char*>(&input),sizeof(input))
                    && f.read(reinterpret_cast<char*>(&batch),sizeof(batch)),"truncated capture");
            check(id,input,true,&batch);
        }
        require(!f.bad() && live-start==expected,"capture record count mismatch");
    }
};

int run(int argc,char** argv) {
    require(argc==2 || argc==7,"usage: row_equivalence SO [existing_empty_dir float.pairs double.pairs frames32.pairs frames64.pairs]");
    Audit test(argc==7?argv[2]:"");
    void* h=dlopen(argv[1],RTLD_NOW|RTLD_LOCAL);
    if (!h) throw std::runtime_error(dlerror());
    const auto query=reinterpret_cast<D6QueryFn>(dlsym(h,D6PREP_ENTRY));
    auto& api=test.api;
    require(query && query(D6PREP_ABI_V1,sizeof(api),&api)==D6_OK && api.defaults && api.prepare &&
            api.version==D6PREP_ABI_V1 && api.size==sizeof(api) && api.max_rows==D6PREP_MAX_ROWS &&
            api.input_bytes==sizeof(D6InputV1) && api.row_bytes==sizeof(D6RowV1) && api.batch_bytes==sizeof(D6BatchV1) &&
            !std::memcmp(api.source_revision,D6_SOURCE_REVISION,41),"reference and plugin ABI/revision");
    D6InputV1 defaults;
    require(api.defaults(&defaults,sizeof(defaults))==D6_OK,"defaults");
    const auto emit=[&](const string& name,const D6InputV1& v,bool expected){test.check(name,v,expected);};
    edgeCases(defaults,emit);
    const auto edges=test.total;
    corpus::matrix(defaults,emit);
    require(test.total-edges==729*3*2 && test.zero && test.full>=2 && test.refused &&
            test.flags==127 && test.mask==8191,"incomplete coverage");
    if (argc==7) {
        test.pairs(argv[3],1510); test.pairs(argv[4],1510);
        test.pairs(argv[5],32); test.pairs(argv[6],32);
    }
    test.files.finish();
    require(dlclose(h)==0,"close");
#ifdef ORIGINAL_ARCHIVE
    const char* origin="standalone_archive";
#else
    const char* origin="original_sources";
#endif
    std::printf("reference=%s edges=%u matrix=4374 live=%u inputs=%u accepted=%u rejected=%u "
                "zero=%u full=%u short_buffers=%u rows=%u comparisons=%u kinds=0x%x flags=0x%x differences=0\n",
                origin,edges,test.live,test.total,test.total-test.refused,test.refused,test.zero,test.full,
                test.shortBuffers,test.rows,test.rows*22,test.mask,test.flags);
    return 0;
}
}
int main(int argc,char** argv) try { return run(argc,argv); }
catch(const std::exception& e) { std::fprintf(stderr,"row_equivalence: %s\n",e.what()); return 1; }
