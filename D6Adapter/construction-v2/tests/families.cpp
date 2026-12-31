// Independent oracle process. Reuse only the pinned test's named input map,
// bit-level serializer, corpus and anchor checks. Its V1 entry is never called.
#define main pinned_v1_oracle_main
#include <row_equivalence.cpp>
#undef main
#include <d6b/prep.h>
#include "PhysXLimitPrep.h"
#include <algorithm>

namespace {
constexpr unsigned limits[]={0,1,1,2,9,12,16,20};
struct Stats { unsigned cases=0,reject=0,empty=0,rows=0,shortCap=0,max=0,axes=0,guard=0; };
D6BApiV2 plugin{};
Stats stats[8];

// Early paths have no ids or masks. Represent their documented row order
// using the same kind and axis vocabulary as the complete source.
template<class T> void promote(const T& t,px::D6DriveRows& dst) {
    dst.count=t.count;dst.locked=t.locked;dst.limited=t.limited;dst.driving=t.driving;
    for(int i=0;i<t.count;i++){
        dst.rows[i]=t.rows[i];
        dst.ids[i]={t.ids[i].axis,static_cast<px::D6DriveRowKind>(t.ids[i].kind)};
    }
}
bool oracle(unsigned f,unsigned axis,const D6InputV1& in,px::D6DriveRows& dst){
    const auto a=pose(in.body[0]),b=pose(in.body[1]);
    const auto d=native(in.desc);
    const auto& x=d.axes[axis];
    using Kind=px::D6DriveRowKind;
    switch(f){
    case D6B_DRIVE:{
        px::LinearDrive p;
        p.axis=int(axis);p.frame0=d.frame0;p.frame1=d.frame1;
        p.targetPosition=x.targetPosition;p.targetVelocity=x.targetVelocity;
        p.stiffness=x.driveStiffness;p.damping=x.driveDamping;p.forceLimit=x.forceLimit;
        p.acceleration=x.acceleration;p.limitsAreForces=d.limitsAreForces;
        if(!px::prepareLinearDrive(p,a,b,dst.rows[0],dst.count))return false;
        if(dst.count){dst.driving=1u<<axis;dst.ids[0]={int(axis),Kind::Drive};}
        return true;
    }
    case D6B_HARD:{
        px::LinearLock p;
        p.axis=int(axis);p.frame0=d.frame0;p.frame1=d.frame1;
        if(!px::prepareLinearLock(p,a,b,dst.rows[0]))return false;
        dst.count=1;dst.locked=1u<<axis;dst.ids[0]={int(axis),Kind::LinearLock};
        return true;
    }
    case D6B_LIMIT:{
        px::LinearLimit p;
        p.axis=int(axis);p.frame0=d.frame0;p.frame1=d.frame1;
        p.lower=x.lower;p.upper=x.upper;p.restitution=x.restitution;p.bounceThreshold=x.bounceThreshold;
        Px1DConstraint pair[2]={};
        if(!px::prepareLinearLimit(p,a,b,pair))return false;
        dst.count=2;dst.limited=1u<<axis;
        for(int i=0;i<2;i++){
            dst.rows[i]=pair[i];dst.ids[i]={int(axis),i==0?Kind::Upper:Kind::Lower};
        }
        return true;
    }
    case D6B_LINEAR3:{
        px::Linear3Rows r{};
        if(!px::prepareLinear3(d,a,b,r))return false;
        promote(r,dst);return true;
    }
    case D6B_D6_LOCK:{
        px::D6LockRows r{};
        if(!px::prepareD6Lock(d,a,b,r))return false;
        promote(r,dst);return true;
    }
    case D6B_D6_LIMIT:{
        px::D6LimitRows r{};
        if(!px::prepareD6Limit(d,a,b,r))return false;
        promote(r,dst);return true;
    }
    case D6B_D6_DRIVE:return px::prepareD6Drive(d,a,b,dst);
    default:throw std::runtime_error("unknown oracle family");
    }
}
template<class T> bool identical(const T& x,const T& y){return !std::memcmp(&x,&y,sizeof(T));}
D6InputV1 defaultsFor(unsigned f,unsigned axis) {
    D6InputV1 in{},expected{};
    require(plugin.defaults(f,axis,&in,sizeof in)==D6_OK,"family defaults");
    expected.version=D6PREP_ABI_V1;expected.size=sizeof expected;
    auto& d=expected.desc;
    const px::D6Drive p;
    for(int k=0;k<2;++k)expected.body[k].q.w=d.frame[k].q.w=1;
    d.angular_target.w=1;d.mass_scale={1,1,1,1};
    d.distance=p.distance;d.tolerance_length=p.toleranceLength;
    d.cone_enabled=p.coneEnabled;d.linear_intervals_enabled=p.linearIntervalsEnabled;
    d.limits_are_forces=p.limitsAreForces;
    d.twist_lower=p.twistLower;d.twist_upper=p.twistUpper;
    d.swing_y=p.swingY;d.swing_z=p.swingZ;
    d.pyramid_y_lower=p.pyramidYLower;d.pyramid_y_upper=p.pyramidYUpper;
    d.pyramid_z_lower=p.pyramidZLower;d.pyramid_z_upper=p.pyramidZUpper;
    d.twist_limit.bounce_threshold=p.twistLimit.bounceThreshold;
    d.swing_limit.bounce_threshold=p.swingLimit.bounceThreshold;
    d.pyramid_limit.bounce_threshold=p.pyramidLimit.bounceThreshold;
    d.distance_limit.bounce_threshold=p.distanceLimit.bounceThreshold;
    d.twist.force_limit=p.twistDrive.forceLimit;d.swing.force_limit=p.swingDrive.forceLimit;
    d.swing1.force_limit=p.swing1Drive.forceLimit;d.swing2.force_limit=p.swing2Drive.forceLimit;
    d.slerp.force_limit=p.slerpDrive.forceLimit;
    for(int k=0;k<3;k++){
        auto& a=d.axis[k];const auto& b=p.axes[k];
        a.lower=b.lower;a.upper=b.upper;
        a.limit.bounce_threshold=b.bounceThreshold;a.drive.force_limit=b.forceLimit;
    }
    auto& a=d.axis[axis];
    if(f==D6B_DRIVE){
        const px::LinearDrive drive;
        a.target_position=drive.targetPosition;a.target_velocity=drive.targetVelocity;
        a.drive={drive.stiffness,drive.damping,drive.forceLimit,uint32_t(drive.acceleration),0};
        d.limits_are_forces=drive.limitsAreForces;
    }
    if(f==D6B_HARD)a.motion=D6_LOCKED;
    if(f==D6B_LIMIT){
        const px::LinearLimit lim;
        a.motion=D6_LIMITED;a.lower=lim.lower;a.upper=lim.upper;
        a.limit.restitution=lim.restitution;a.limit.bounce_threshold=lim.bounceThreshold;
    }
    require(identical(in,expected),"default descriptor family="+std::to_string(f)+" axis="+std::to_string(axis));
    return in;
}

void test(unsigned f,unsigned axis,const D6InputV1& in,const string& label,bool accepted=true,int count=-1){
    auto& s=stats[f];
    const string name="family="+std::to_string(f)+" axis="+std::to_string(axis)+" "+label;
    px::D6DriveRows original{};
    require(oracle(f,axis,in,original)==accepted,name+" unexpected upstream admission");
    D6BatchV1 got;std::memset(&got,0xa5,sizeof got);
    const auto untouched=got;const auto before=in;
    const D6Status rc=plugin.prepare(f,axis,&in,sizeof in,&got,sizeof got,D6PREP_MAX_ROWS);
    ++s.cases;s.axes|=1u<<axis;
    require(identical(before,in),name+" input changed");
    require((rc==D6_OK)==accepted,name+" status="+std::to_string(rc));
    if(!accepted){
        require(identical(untouched,got),name+" rejected result was published");
        ++s.reject;return;
    }
    require(got.version==D6PREP_ABI_V1 && got.size==sizeof got && got.count==unsigned(original.count)
        && got.count<=limits[f] && (count<0 || got.count==unsigned(count)),name+" row count or ABI");
    require(got.locked==original.locked && got.limited==original.limited && got.driving==original.driving,name+" masks");
    if(f>=D6B_LINEAR3)checkFrame(in,got,name);
    else {
        const auto ca=pose(in.body[0])*pose(in.desc.frame[0]);
        const auto cb=pose(in.body[1])*pose(in.desc.frame[1]);
        require(equal(ca.p,got.anchor[0]) && equal(cb.p,got.anchor[1])
            && equal(cb.p-point(in.body[0].p),got.body0_world_offset),name+" early anchor or lever arm");
        require(identical(in.desc.mass_scale,got.mass_scale),name+" mass scale");
    }
    for(unsigned i=0;i<got.count;i++){
        const auto a=sourceWords(original,i),b=externalWords(got.rows[i]);
        for(size_t k=0;k<a.size();k++)if(a[k]!=b[k])
            throw std::runtime_error(name+" ordinal "+std::to_string(i)+" field "+fields[k]);
    }
    D6BatchV1 retry{};
    require(plugin.prepare(f,axis,&in,sizeof in,&retry,sizeof retry,got.count)==D6_OK
        && identical(retry,got),name+" exact capacity and deterministic tail");
    if(got.count){
        retry=untouched;
        require(plugin.prepare(f,axis,&in,sizeof in,&retry,sizeof retry,got.count-1)==D6_CAPACITY
            && identical(retry,untouched),name+" short buffer");
        ++s.shortCap;
    }else ++s.empty;
    s.max=std::max(s.max,got.count);s.rows+=got.count;
}
void guards(unsigned f,unsigned axis,const D6InputV1& in){
    const auto invalidAxis=f<=D6B_LIMIT?3u:1u;
    const auto check=[&](D6Status rc,D6Status expected,bool intact){
        require(rc==expected && intact,"guard family="+std::to_string(f)+" got="+std::to_string(rc)
            +" expected="+std::to_string(expected));
        ++stats[f].guard;
    };
    D6InputV1 tmp;std::memset(&tmp,0x5a,sizeof tmp);const auto original=tmp;
    D6BatchV1 out;std::memset(&out,0xa5,sizeof out);const auto saved=out;
    const auto inputGuard=[&](unsigned family,unsigned a,unsigned n,D6Status expected){
        const auto rc=plugin.defaults(family,a,&tmp,n);
        check(rc,expected,identical(tmp,original));
    };
    inputGuard(0,0,sizeof tmp,D6_INVALID);
    inputGuard(f,invalidAxis,sizeof tmp,D6_INVALID);
    inputGuard(f,axis,sizeof tmp-1,D6_BUFFER_SIZE);
    const auto reject=[&](unsigned family,unsigned a,D6InputV1 x,unsigned n,unsigned m,unsigned cap,D6Status status){
        const auto rc=plugin.prepare(family,a,&x,n,&out,m,cap);
        check(rc,status,identical(out,saved));
    };
    const auto fail=[&](const D6InputV1& x,D6Status status){
        reject(f,axis,x,sizeof in,sizeof out,20,status);
    };
    reject(8,0,in,sizeof in,sizeof out,20,D6_INVALID);
    reject(f,invalidAxis,in,sizeof in,sizeof out,20,D6_INVALID);
    reject(f,axis,in,sizeof in-1,sizeof out,20,D6_BUFFER_SIZE);
    reject(f,axis,in,sizeof in,sizeof out-1,20,D6_BUFFER_SIZE);
    reject(f,axis,in,sizeof in,sizeof out,21,D6_CAPACITY);
    auto bad=in;bad.version=D6B_ABI_V2;fail(bad,D6_ABI_MISMATCH);
    bad=in;bad.size--;fail(bad,D6_BUFFER_SIZE);
    if(f!=D6B_D6_DRIVE){
        bad=in;bad.desc.mass_scale.angular0=0;fail(bad,D6_UNSUPPORTED);
        bad=in;bad.desc.slerp.damping=1;fail(bad,D6_UNSUPPORTED);
    }
    if(f<=D6B_LIMIT){
        bad=in;bad.desc.axis[(axis+1)%3].drive.damping=1;fail(bad,D6_UNSUPPORTED);
        bad=in;bad.desc.axis[axis].drive.output_force=1;fail(bad,D6_UNSUPPORTED);
        bad=in;bad.desc.axis[axis].motion=(bad.desc.axis[axis].motion+1)%3;fail(bad,D6_UNSUPPORTED);
    }
    if(f==D6B_HARD || f==D6B_LIMIT){
        bad=in;bad.desc.limits_are_forces=0;fail(bad,D6_UNSUPPORTED);
        bad=in;bad.desc.axis[axis].limit.stiffness=1;fail(bad,D6_UNSUPPORTED);
    }
    if(f==D6B_LINEAR3){bad=in;bad.desc.angular_locked=1;fail(bad,D6_UNSUPPORTED);}
    if(f==D6B_D6_LOCK){bad=in;bad.desc.angular_limited=1;fail(bad,D6_UNSUPPORTED);}
    if(f==D6B_D6_LIMIT){bad=in;bad.desc.distance_enabled=1;fail(bad,D6_UNSUPPORTED);}
}
void singleAxis(unsigned f,unsigned axis){
    const auto input=defaultsFor(f,axis);
    guards(f,axis,input);test(f,axis,input,"defaults",true,int(limits[f]));
    corpus::Generator g;
    for(unsigned i=0;i<64;i++){
        auto v=input;
        for(unsigned j=0;j<2;j++){v.body[j]=g.pose();v.desc.frame[j]=g.pose();}
        auto& a=v.desc.axis[axis];
        if(f==D6B_DRIVE){
            a.drive=g.drive();a.drive.output_force=0;
            if(i%4==0)a.drive.force_limit=0;
            a.target_position=g.symmetric();a.target_velocity=g.symmetric();v.desc.limits_are_forces=i%2;
        }else if(f==D6B_LIMIT){
            a.lower=-g.pos();a.upper=g.pos();a.limit.restitution=i%2?g.pos():0;
            a.limit.bounce_threshold=g.pos();
        }
        const auto id=std::to_string(i);
        test(f,axis,v,id+"_ab");
        std::swap(v.body[0],v.body[1]);
        test(f,axis,v,id+"_ba");
    }
    auto v=input;
    if(f==D6B_DRIVE){
        auto& a=v.desc.axis[axis];
        a.drive.stiffness=0;a.drive.damping=0;test(f,axis,v,"disabled",true,0);
        a.drive.damping=-1;test(f,axis,v,"bad_damping",false);
    }
    if(f==D6B_LIMIT){
        auto& a=v.desc.axis[axis];
        a.lower=a.upper=0;test(f,axis,v,"zero_width_strict",false);
        a.upper=1;a.limit.restitution=1.1f;test(f,axis,v,"bad_bounce",false);
    }
    v=input;v.desc.frame[0].q.w=.995f;test(f,axis,v,"raw_nonunit",false);
}
void multiAxis(unsigned f){
    const auto input=defaultsFor(f,0);
    guards(f,0,input);test(f,0,input,"all_free",true,0);
    // The original generator spans free, limited, locked in base 3. Only
    // configure fields the selected independent preparation unit owns.
    corpus::Generator g;
    const unsigned end=f==D6B_LINEAR3?27u:f==D6B_D6_LOCK?216u:729u;
    for(unsigned i=0;i<end;i++){
        auto v=input;
        auto& d=v.desc;
        const auto m=g.sample(input,i,D6_LEGACY);
        for(int j=0;j<2;j++){v.body[j]=m.body[j];d.frame[j]=m.desc.frame[j];}
        for(int j=0;j<3;j++)d.axis[j]=m.desc.axis[j];
        d.limits_are_forces=m.desc.limits_are_forces;
        if(f>=D6B_D6_LOCK){d.angular_locked=i/27;d.extended_limits=m.desc.extended_limits;}
        if(f>=D6B_D6_LIMIT){
            d.angular_locked=m.desc.angular_locked;d.angular_limited=m.desc.angular_limited;
            d.swing_limit=m.desc.swing_limit;d.twist_limit=m.desc.twist_limit;
            d.pyramid_enabled=m.desc.pyramid_enabled;d.pyramid_limit=m.desc.pyramid_limit;
            d.cone_enabled=m.desc.cone_enabled;
        }
        if(f==D6B_D6_DRIVE)v=m;
        test(f,0,v,"motion_"+std::to_string(i));
    }
    auto v=input;
    auto& a=v.desc.axis[0];a.lower=a.upper=0;a.motion=D6_LIMITED;
    test(f,0,v,"equal_hard",true,2);
    a.motion=D6_LOCKED;test(f,0,v,"locked",true,1);
    a.motion=D6_LIMITED;a.limit.restitution=.5f;test(f,0,v,"equal_restitution",false);
    a.limit.stiffness=16;test(f,0,v,"equal_soft_inside",true,0);
    v.body[1].p.x=.01f;test(f,0,v,"equal_soft_outside",true,1);
    if(f>=D6B_D6_LOCK){
        for(int sign=-1;sign<=1;sign++){
            auto singular=input;singular.desc.angular_locked=7;singular.desc.extended_limits=1;
            singular.body[1].q={1,0,0,sign*std::numeric_limits<float>::epsilon()};
            test(f,0,singular,"signed_half_"+std::to_string(sign),true,3);
        }
    }
    if(f>=D6B_D6_LIMIT){
        auto bad=input;bad.desc.angular_locked=bad.desc.angular_limited=1;
        test(f,0,bad,"overlap",false);
        bad=input;bad.desc.angular_limited=2;bad.desc.pyramid_enabled=1;
        test(f,0,bad,"pyramid_other_free",false);
    }
    if(f==D6B_D6_DRIVE){
        edgeCases(input,[&](const string& name,const D6InputV1& edge,bool expect){
            test(f,0,edge,name,expect);
        });
    }else{
        for(auto& x:v.desc.axis){x.motion=D6_LIMITED;x.drive={5,2,1,1,1};x.limit={};x.lower=-1;x.upper=1;}
        if(f==D6B_D6_LOCK)v.desc.angular_locked=7;
        if(f==D6B_D6_LIMIT){
            v.desc.angular_limited=7;v.desc.pyramid_enabled=1;
            v.body[1].q={0,.6f,0,.8f};
        }
        test(f,0,v,"full",true,int(limits[f]));
    }
}
}
int main(int argc,char** argv)try{
    require(argc==2,"usage: families /absolute/path/libD6Build.so");
    auto* image=dlopen(argv[1],RTLD_LOCAL|RTLD_NOW);
    if(!image)throw std::runtime_error(dlerror());
    auto query=reinterpret_cast<decltype(&d6b_query)>(dlsym(image,D6B_ENTRY));
    require(query!=nullptr,"missing query entry");
    require(query(D6B_ABI_V2,sizeof plugin,&plugin)==D6_OK,"query");
    const auto old=plugin;
    require(query(D6PREP_ABI_V1,sizeof plugin,&plugin)==D6_ABI_MISMATCH && identical(old,plugin),"query version");
    require(query(D6B_ABI_V2,sizeof plugin-1,&plugin)==D6_BUFFER_SIZE && identical(old,plugin),"query size");
    require(plugin.version==D6B_ABI_V2 && plugin.size==sizeof plugin && plugin.input_bytes==sizeof(D6InputV1)
        && plugin.batch_bytes==sizeof(D6BatchV1) && plugin.max_rows==20 && plugin.defaults && plugin.prepare
        && plugin.capacity && !plugin.capacity(0) && !plugin.capacity(8),"table");
    for(unsigned f=1;f<=7;f++){
        require(plugin.capacity(f)==limits[f],"family capacity");
        if(f<=D6B_LIMIT)for(unsigned i=0;i<3;i++)singleAxis(f,i);
        else multiAxis(f);
        const auto& s=stats[f];
        require(s.max==limits[f] && s.axes==(f<=D6B_LIMIT?7u:1u) && s.reject>0 && s.rows>0
            && (s.empty || f==D6B_LIMIT || f==D6B_HARD),"coverage family "+std::to_string(f));
        std::printf("family=%u cases=%u rejected=%u zero=%u max=%u rows=%u fields=%u short=%u guards=%u differences=0\n",
                    f,s.cases,s.reject,s.empty,s.max,s.rows,s.rows*22,s.shortCap,s.guard);
    }
    require(dlclose(image)==0,"unload");
    std::puts("PASS families=7");
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"families: %s\n",e.what());return 1;}
