#define main step4_lifecycle_main
#include "lifecycle.cpp"
#undef main
#include <d6u/parameters.h>
#include <foundation/PxQuat.h>
#include "domain.hpp"

namespace {
using Q=physx::PxQuat;
D6UParametersV2 u{};
template<class T> bool equalBytes(const T& x,const T& y){return std::memcmp(&x,&y,sizeof x)==0;}
D6Quat& slot(D6DescV1& d,int i){return i<2?d.frame[i].q:d.angular_target;}
float word(uint32_t i){float f;std::memcpy(&f,&i,4);return f;}
D6Quat pack(Q q){return {q.x,q.y,q.z,q.w};}
Q asQ(D6Quat q){return Q(q.x,q.y,q.z,q.w);}
D6OState state(Test& t,D6XHandle w){
    D6OState s{};OK(t.ext.state(w,bodyID,&s,sizeof s));return s;
}
D6OJoint config(Test& t,D6XHandle w){
    D6OJoint j{};OK(t.ext.get_joint(w,driveID,&j,sizeof j));return j;
}
D6Status commit(Test& t,const D6DescV1& d){return u.set_parameters(t.a,driveID,&d,sizeof d);}
void push(Test& t,D6XHandle w,uint32_t action){
    D6OChange c{};c.version=abi;c.size=sizeof c;c.id=bodyID;c.action=action;
    if(action==D6O_FORCE){c.linear={2,3,4};c.angular={1,0,0};}
    OK(t.ext.change(w,&c,sizeof c));
}
D6UPreviewV2 preview(Test& t,const D6DescV1& d){
    const auto before=t.read(t.a);
    D6UPreviewV2 v{};
    OK(u.preview(t.a,driveID,&d,sizeof d,&v,sizeof v));
    CHECK(v.version==abi && v.size==sizeof v && v.id==driveID && v.revision==before.revision);
    CHECK(v.input.size==sizeof v.input && v.input.version==D6PREP_ABI_V1);
    CHECK(equalBytes(before,t.read(t.a)));
    auto expected=d;
    for(int i=0;i<3;++i)slot(expected,i)=pack(asQ(slot(expected,i)).getNormalized());
    CHECK(equalBytes(v.input.desc,expected));
    D6BatchV1 rows{};
    OK(t.api.prepare(t.session,&v.input,sizeof v.input,&rows,sizeof rows,D6PREP_MAX_ROWS));
    CHECK(v.count==rows.count && v.locked==rows.locked && v.limited==rows.limited && v.driving==rows.driving);
    CHECK(!std::memcmp(rows.rows,v.rows,v.count*sizeof(D6RowV1)));
    return v;
}
void cleared(Test& t,uint64_t old){
    const auto r=t.read(t.a);
    CHECK(r.revision==old+1 && !r.rows_valid && !r.feedback_valid && !r.cache_valid && !r.snapshot_valid);
}
void denied(Test& t,D6DescV1 d){
    const auto s=state(t,t.a);const auto r=t.read(t.a);const auto j=config(t,t.a);
    D6UPreviewV2 v;std::memset(&v,0x55,sizeof v);const auto marker=v;
    rejected(u.preview(t.a,driveID,&d,sizeof d,&v,sizeof v));
    CHECK(equalBytes(v,marker));rejected(commit(t,d));
    auto bad=j;bad.desc=d;bad.options^=D6O_FEEDBACK;bad.break_force=0;
    rejected(t.ext.update(t.a,&bad,sizeof bad));
    CHECK(equalBytes(r,t.read(t.a)) && equalBytes(s,state(t,t.a)) && equalBytes(j,config(t,t.a)));
}
void exercise(Test& t,const std::vector<domain14::Case>& cases){
    unsigned accept=0,reject=0;
    for(const auto& c:cases){
        auto j=t.motor;j.id=117;j.desc=c.desc;
        const auto rc=t.ext.add_joint(t.a,&j,sizeof j);
        if((rc==D6_OK)!=c.accept)std::fprintf(stderr,"%s constructor rc=%d\n",c.name.c_str(),rc);
        if(c.accept){OK(rc);OK(t.ext.remove_joint(t.a,j.id));}
        else rejected(rc);
    }
    for(auto w:{t.a,t.b}){
        OK(t.ext.add_joint(w,&t.motor,sizeof t.motor));
        t.step(w);t.step(w);push(t,w,D6O_FORCE);
    }
    const auto r=t.read(t.a);const auto s=state(t,t.a);
    CHECK(r.rows_valid && r.cache_valid && r.feedback_valid && r.snapshot_valid && s.force.x==2 && s.torque.x==1);
    OK(t.ext.update(t.a,&t.motor,sizeof t.motor));
    CHECK(equalBytes(r,t.read(t.a)));
    D6UPreviewV2 v{};v.size=9;const auto marker=v;
    const auto& p=t.motor.desc;
    RC(u.preview(t.a,driveID,&p,sizeof p,&v,sizeof v-1),D6_BUFFER_SIZE);
    RC(u.preview(t.a,driveID,&p,sizeof p-1,&v,sizeof v),D6_BUFFER_SIZE);
    RC(u.preview(t.a,driveID,&p,sizeof p,nullptr,sizeof v),D6_INVALID);
    RC(u.set_parameters(t.a,driveID,nullptr,sizeof p),D6_INVALID);
    RC(u.set_parameters(t.a,driveID,&p,sizeof p-1),D6_BUFFER_SIZE);
    CHECK(u.preview(t.a,111,&p,sizeof p,&v,sizeof v)!=D6_OK && equalBytes(v,marker));
    CHECK(u.set_parameters(t.a,111,&p,sizeof p)!=D6_OK);
    for(int k=0;k<7;++k){
        auto j=t.motor;j.desc.axis[0].target_velocity=9;
        switch(k){
            case 0:j.options|=0x8000;break;
            case 1:j.break_force=-1;break;
            case 2:j.break_torque=NAN;break;
            case 3:j.bodies[0]=123;break;
            case 4:j.disable_collision^=1;break;
            case 5:j.reserved=1;break;
            case 6:j.break_force=INFINITY;break;
        }
        rejected(t.ext.update(t.a,&j,sizeof j));
    }
    for(const auto& c:cases)if(!c.accept){denied(t,c.desc);++reject;}
    CHECK(equalBytes(r,t.read(t.a)) && equalBytes(s,state(t,t.a)) && equalBytes(config(t,t.a),t.motor));
    for(int frame=0;frame<3;++frame){
        t.step(t.a);t.step(t.b);
        CHECK(equalBytes(state(t,t.a),state(t,t.b)) && equalBytes(t.read(t.a),t.read(t.b)));
    }
    auto revision=t.read(t.a).revision;
    OK(commit(t,p));cleared(t,revision);
    auto combined=t.motor;combined.options^=D6O_SNAPSHOT;combined.break_force=300;
    combined.desc.axis[0].target_velocity=9;
    OK(t.ext.update(t.a,&combined,sizeof combined));cleared(t,revision+1);
    CHECK(equalBytes(combined,config(t,t.a)));
    combined.options^=D6O_FEEDBACK;
    OK(t.ext.update(t.a,&combined,sizeof combined));CHECK(t.read(t.a).revision==revision+2);
    push(t,t.a,D6O_SLEEP);
    auto asleep=state(t,t.a);
    denied(t,cases.front().desc);preview(t,p);
    CHECK(equalBytes(asleep,state(t,t.a)));OK(commit(t,p));CHECK(state(t,t.a).activation!=asleep.activation);
    for(const auto& c:cases)if(c.accept){
        auto v=preview(t,c.desc);
        OK(commit(t,c.desc));cleared(t,v.revision);
        CHECK(equalBytes(c.desc,config(t,t.a).desc));
        auto j=config(t,t.a);
        j.desc=t.motor.desc;j.desc.axis[0].target_velocity=-10;
        OK(t.ext.update(t.a,&j,sizeof j));
        auto old=t.read(t.a).revision;
        j.desc=c.desc;OK(t.ext.update(t.a,&j,sizeof j));cleared(t,old);
        CHECK(equalBytes(c.desc,config(t,t.a).desc));++accept;
    }
    CHECK(accept==128 && reject==253);
    std::printf("D6O domain cases=%zu accepted=%u rejected=%u paired_frames=3\n",cases.size(),accept,reject);
}
void orientation(Test& t,D6DescV1 base){
    OK(t.ext.destroy(t.a));t.a=0;
    OK(t.ext.create(t.session,&t.world,sizeof t.world,&t.a));
    OK(t.ext.add_body(t.a,&t.body,sizeof t.body));
    OK(t.ext.add_joint(t.a,&t.motor,sizeof t.motor));
    base.angular_config=D6_SWING_TWIST;base.twist={30,4,1000,0,1};
    const Q q=Q(.2f,.3f,.4f,.5f).getNormalized();
    const Q ident(0,0,0,1);
    const Q witness(word(0x3f13cd32u),word(0x3f13cd3au),0,word(0x3f13cd33u));
    CHECK(witness.isUnit() && !equalBytes(pack(witness.getNormalized()),pack(witness.getNormalized().getNormalized())));
    unsigned count=0,strict=0,edges=0;
    auto probe=[&](D6DescV1 d){
        auto v=preview(t,d);
        auto raw=v.input;raw.desc=d;
        bool unit=true;for(int i=0;i<3;++i)unit&=asQ(slot(d,i)).isUnit();
        D6BatchV1 batch{};batch.size=7;const auto marker=batch;
        auto rc=t.api.prepare(t.session,&raw,sizeof raw,&batch,sizeof batch,D6PREP_MAX_ROWS);
        if(unit){OK(rc);++strict;}else{rejected(rc);CHECK(equalBytes(marker,batch));}
        OK(commit(t,d));cleared(t,v.revision);CHECK(equalBytes(config(t,t.a).desc,d));
        ++count;
    };
    for(int k=0;k<3;++k){
        for(Q x:{ident,q,-q,q*.9995f,q*1.0005f,ident*.995f,ident*1.005f,q*.995f,q*1.005f,witness}){
            auto d=base;slot(d,k)=pack(x);probe(d);
        }
        for(float s:{.99f,1.01f,.999f,1.001f})for(float dir:{0.f,1.f,2.f}){
            auto d=base;Q x=ident*std::nextafter(s,dir);slot(d,k)=pack(x);
            if(x.isSane())probe(d);else denied(t,d);
            ++edges;
        }
    }
    for(int sign:{-1,1}){
        auto d=base;slot(d,0)=slot(d,2)=pack(q*(sign<0?.995f:1.005f));
        slot(d,1)=pack(-q*(sign<0?1.005f:.995f));probe(d);
    }
    for(int k=0;k<4;++k){
        auto j=t.motor;j.id=119;j.desc=base;
        for(int i=0;i<3;++i)if(i==k || k==3)slot(j.desc,i)=pack(q*.995f);
        OK(t.ext.add_joint(t.a,&j,sizeof j));
        D6OResult result{};OK(t.ext.result(t.a,j.id,&result,sizeof result));
        CHECK(result.revision==1);
        OK(t.ext.remove_joint(t.a,j.id));
    }
    auto d=base;d.extended_limits=1;OK(commit(t,d));
    D6Quat pair[2]={{0,0,0,1},{0,0,0,-1}};
    OK(t.ext.control(t.a,driveID,D6O_SET_QUAT,pair,2));CHECK(t.read(t.a).quaternion_valid);
    d.frame[0].p.x=0.25f;OK(commit(t,d));auto r=t.read(t.a);
    CHECK(r.quaternion_valid && r.quaternion[1].w==-1);
    auto bad=d;bad.extended_limits=0;bad.angular_target.w=0;denied(t,bad);
    d.extended_limits=0;OK(commit(t,d));CHECK(!t.read(t.a).quaternion_valid);
    for(int k=0;k<3;++k){
        auto a=base;slot(a,k)=pack(witness);
        a.frame[0].p.x=.2f;a.frame[1].p.y=.3f;
        const auto v=preview(t,a);
        OK(commit(t,a));t.step(t.a);const auto got=t.read(t.a);
        CHECK(got.rows_valid && got.source_count==v.count && got.source_count>0);
        CHECK(!std::memcmp(v.rows,got.source,v.count*sizeof(D6RowV1)));
    }
    std::printf("D6O normalization accepted=%u raw_unit=%u edge_probes=%u constructors=4 witness_live=3\n",count,strict,edges);
}
}
int main(int argc,char** argv)try{
    CHECK(argc==2);
    Test t;t.open(argv[1]);
    OK(t.api.extension(t.session,D6U_EXT_PARAMETERS,abi,sizeof u,&u));
    D6InputV1 base{};OK(t.api.defaults(t.session,&base,sizeof base));
    for(auto w:{&t.a,&t.b}){
        OK(t.ext.create(t.session,&t.world,sizeof t.world,w));
        OK(t.ext.add_body(*w,&t.body,sizeof t.body));
    }
    exercise(t,domain14::cases(base.desc));orientation(t,base.desc);
    std::printf("D6U ORIGINAL PASS checks=%u\n",checks);
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return 1;}
