// Public ABI client only. Live D6O worker -> D6U preview -> V1 shader -> actual phases.
#include <d6u/parameters.h>
#include <d6b/prep.h>
#include <dlfcn.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include "corpus.hpp"
#include "domain.hpp"

namespace {
constexpr auto version=D6X_ABI_V2;
constexpr float dt=1.f/128;
D6XApiV2 api{};
D6XOriginalV2 o{};
D6XPolicyV2 pol{};
D6UParametersV2 u{};
D6XHandle mod=0,sess=0;
D6InputV1 base{};
std::string current;
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__));}while(0)
#define OK(x) do{int rc0_=(x);if(rc0_)throw std::runtime_error(std::string(#x)+" line "+std::to_string(__LINE__)+" rc "+std::to_string(rc0_));}while(0)
std::ofstream cases,rows,zwidth,domain;
unsigned serial=0;
bool reject(int q){return q==D6_SOURCE_REJECTED||q==D6_INVALID||q==D6_UNSUPPORTED;}
template<class T> bool same(const T& a,const T& b){return std::memcmp(&a,&b,sizeof a)==0;}
bool finite(D6Vec3 v){return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z);}
uint64_t hash(const void* v,size_t n){
    auto p=static_cast<const unsigned char*>(v);uint64_t h=1469598103934665603ULL;
    for(size_t j=0;j<n;++j){h^=p[j];h*=1099511628211ULL;}return h;
}
void writeV(D6Vec3 v){rows<<','<<v.x<<','<<v.y<<','<<v.z;}
void rowOut(const D6RowV1& v){
    rows<<','<<v.kind<<','<<v.axis<<','<<v.flags<<','<<v.solve_hint;
    writeV(v.linear0);writeV(v.angular0);writeV(v.linear1);writeV(v.angular1);
    rows<<','<<v.geometric_error<<','<<v.velocity_target<<','<<v.min_impulse<<','<<v.max_impulse<<','<<v.mod0<<','<<v.mod1;
}
void bodyChange(D6XHandle w,uint64_t id,unsigned action,D6Pose pose={},D6Vec3 speed={},D6Vec3 angular={}){
    D6OChange q{};q.version=version;q.size=sizeof q;q.id=id;q.action=action;
    q.pose=pose;q.linear=speed;q.angular=angular;OK(o.change(w,&q,sizeof q));
}
struct Verdict{
    int pre=-1,raw=-1,set=-1,step=-1,live=-1,model=-1,plan=-1,coeff=-1;
    uint32_t phases=0,snapshot=0,feedback=0,n=0,m=0,omitted=0,position=0,velocity=0;
    float maxResponse=0,maxFactor=0,maxTranspose=0;
    float vx=0,wx=0,force=0,torque=0;
    uint64_t h=0,h2=0;
    std::string message;
};
struct Scene{
    D6XHandle w=0;
    D6OBody body{};D6OJoint joint{};D6OWorld config{};
    int type;bool seeded=false;
    explicit Scene(int kind=0,unsigned flags=0,float mass=1):type(kind){
        OK(o.defaults(&config,sizeof config,&body,sizeof body,&joint,sizeof joint));
        config.solver_mode=0;config.flags=flags;config.gravity={};
        config.iterations=6;config.position_iterations=4;config.velocity_iterations=2;
        OK(o.create(sess,&config,sizeof config,&w));
        body.gyro=0;body.mask=0;body.flags=D6O_NEVER_SLEEP;
        joint.id=11;joint.options=D6O_FEEDBACK|D6O_SNAPSHOT;joint.disable_collision=1;
        for(int j=0;j<2;++j){
            auto a=body;a.id=j+1;
            if(j==0&&type==1)continue;
            if(j==0&&(type==2||type==3)){
                a.mass=0;a.inertia={};if(type==3)a.flags|=D6O_KINEMATIC;
            } else if(j==1)a.mass=mass;
            OK(o.add_body(w,&a,sizeof a));joint.bodies[j]=a.id;
        }
        OK(o.add_joint(w,&joint,sizeof joint));
    }
    Scene(const Scene&)=delete;
    ~Scene(){if(w)o.destroy(w);}
    D6OResult get(){D6OResult r{};OK(o.result(w,11,&r,sizeof r));return r;}
    D6OState state(int id){D6OState s{};OK(o.state(w,id,&s,sizeof s));return s;}
    void atomic(){
        for(const auto& e:domain14::cases(base.desc)){
            current=e.name;
            auto before=get();auto sb=state(2);
            D6UPreviewV2 v{};v.id=999;auto vb=v;
            int pr=u.preview(w,11,&e.desc,sizeof e.desc,&v,sizeof v);
            CHECK(same(before,get())&&same(sb,state(2)));
            int rc=u.set_parameters(w,11,&e.desc,sizeof e.desc);
            if(e.accept){
                CHECK(pr==0&&rc==0);
                CHECK(get().revision==before.revision+1);
            }else CHECK(reject(pr)&&reject(rc)&&same(v,vb)&&same(before,get())&&same(sb,state(2)));
            domain<<e.name<<','<<int(e.accept)<<','<<pr<<','<<rc<<','<<before.revision<<','<<get().revision<<'\n';
        }
    }
    Verdict run(const std::string& name,const std::string& group,const D6InputV1& x,
                float h=dt,float vx=0,bool planCheck=false,bool drift=false){
        current=name; ++serial;Verdict t;
        if(seeded){OK(o.control(w,11,D6O_CLEAR_QUAT,nullptr,0));seeded=false;}
        for(int j=0;j<2;++j)if(joint.bodies[j]&&!drift){
            bodyChange(w,j+1,D6O_POSE,x.body[j]);
            if(j||!type)bodyChange(w,j+1,D6O_VELOCITY,{},D6Vec3{j?vx:0,0,0});
        }
        // Explicitly reset only the representation of an extended cover between independent inputs.

        auto prior=get();auto priorState=state(2);
        D6UPreviewV2 v{};
        t.pre=u.preview(w,11,&x.desc,sizeof x.desc,&v,sizeof v);
        CHECK(same(prior,get())&&same(priorState,state(2)));
        D6BatchV1 b{};
        if(!t.pre){
            CHECK(v.count<=20&&v.revision==prior.revision&&v.id==11);
            t.raw=api.prepare(sess,&v.input,sizeof v.input,&b,sizeof b,20);
            CHECK(t.raw==0&&b.count==v.count&&b.locked==v.locked&&b.limited==v.limited&&b.driving==v.driving);
            CHECK(!std::memcmp(v.rows,b.rows,b.count*sizeof(D6RowV1)));
            t.n=v.count;t.h=hash(b.rows,b.count*sizeof(D6RowV1));
            if(b.count){
                D6BatchV1 shortOut{};shortOut.count=99;const auto marker=shortOut;
                CHECK(api.prepare(sess,&v.input,sizeof v.input,&shortOut,sizeof shortOut,b.count-1)==D6_CAPACITY);
                CHECK(same(shortOut,marker));
            }
        }else CHECK(reject(t.pre));
        t.set=u.set_parameters(w,11,&x.desc,sizeof x.desc);
        if(t.set){CHECK(reject(t.set)&&same(prior,get())&&same(priorState,state(2)));}
        else{
            CHECK(!t.pre&&get().revision==prior.revision+1);
            if(x.desc.extended_limits && group!="missing_seed"){
                D6Quat pair[]={x.body[0].q,x.body[1].q};
                OK(o.control(w,11,D6O_SET_QUAT,pair,2));
                // The seed chooses only a hemisphere. The solver uses the live COM basis,
                // converted and normalized at execution time, not the original seed components.
                seeded=true;
                auto st=get();CHECK(st.quaternion_valid);
                auto raw=v.input;
                for(unsigned i=0;i<2;++i){
                    auto& p=raw.body[i].q;
                    const auto& q=pair[i];
                    const auto dot=p.x*q.x+p.y*q.y+p.z*q.z+p.w*q.w;
                    CHECK(std::abs(dot)>1-1.e-5f);
                    if(dot<0)p={-p.x,-p.y,-p.z,-p.w};
                    CHECK(same(p,st.quaternion[i]));
                }
                OK(api.prepare(sess,&raw,sizeof raw,&b,sizeof b,20));
                t.n=b.count;t.h=hash(b.rows,b.count*sizeof(D6RowV1));
            }
            D6OStep step{version,sizeof step,h,h,1,0};D6OStats s{};
            t.step=o.step(w,&step,sizeof step,&s,sizeof s);
            if(t.step){
                CHECK(reject(t.step));
                char message[256]{};o.last_error(w,message,sizeof message);
                t.message=message;
                for(auto& c:t.message)if(c==','||c=='\n'||c=='\r')c=' ';
            }else{
                auto r=get();auto y=state(2);
                CHECK(s.completed==1&&s.requested==1&&r.count<=20&&r.source_count<=20);
                CHECK(finite(y.linear)&&finite(y.angular)&&finite(y.pose.p));
                t.m=r.count;t.omitted=r.omitted;t.position=s.position_phases;t.velocity=s.velocity_phases;
                t.phases=s.position_phases&&s.velocity_phases;t.snapshot=r.snapshot_valid;t.feedback=r.feedback_valid;
                t.h2=hash(r.source,r.source_count*sizeof(D6RowV1));
                t.live=r.rows_valid&&r.source_count==b.count&&r.locked==b.locked&&r.limited==b.limited&&r.driving==b.driving
                    &&!std::memcmp(r.source,b.rows,b.count*sizeof(D6RowV1));
                t.vx=y.linear.x;t.wx=y.angular.x;t.force=r.feedback.force.x;t.torque=r.feedback.torque.x;
                D6PolicyPlanV1 plan{};
                if(planCheck&&t.live){
                    D6MetricV1 metric{};
                    for(unsigned k=0;k<2;++k)if(k||type==0){
                        metric.inverse_mass[k]=state(k+1).inverse_mass;
                        metric.local[k]={1,1,1};
                        metric.root[k][0]=metric.inertia[k][0]={1,0,0};
                        metric.root[k][1]=metric.inertia[k][1]={0,1,0};
                        metric.root[k][2]=metric.inertia[k][2]={0,0,1};
                    }
                    t.model=pol.transform(sess,&b,sizeof b,&metric,sizeof metric,x.desc.preprocessing,
                      x.desc.omit_zero_equalities,x.desc.limits_are_forces,&plan,sizeof plan);
                    if(!t.model){t.plan=(plan.active.count==r.count&&plan.omitted==r.omitted);t.coeff=1;}
                }
                float lp[20]{},lv[20]{};
                for(unsigned i=0;i<r.count;++i){
                    auto& q=r.diag[i];
                    CHECK(std::isfinite(q.position_rhs)&&std::isfinite(q.velocity_rhs)&&std::isfinite(q.position_impulse)&&std::isfinite(q.velocity_impulse));
                    CHECK(std::isfinite(q.response)&&std::isfinite(q.initial_speed)&&std::isfinite(q.inverse_diagonal)&&std::isfinite(q.cfm));
                    CHECK(r.origin[i]>=0&&unsigned(r.origin[i])<r.source_count&&r.index[i]>=0&&r.index[i]<20);
                    for(unsigned k=0;k<r.source_count;++k){lp[k]+=r.weights[i][k]*q.position_impulse;lv[k]+=r.weights[i][k]*q.velocity_impulse;}
                    D6CoefficientsV1 c{};int rc=-1;
                    if(t.model==0){
                        t.plan&=plan.origin[i]==r.origin[i]&&int(plan.index[i])==r.index[i]&&same(plan.active.rows[i],r.prepared[i])
                           &&!std::memcmp(plan.weights[i],r.weights[i],sizeof(float)*r.source_count);
                        t.maxResponse=std::max(t.maxResponse,std::abs(plan.response[i]-q.response));
                        rc=pol.coefficients(sess,&r.prepared[i],sizeof(D6RowV1),h,q.response,q.initial_speed,
                                  x.desc.allow_small_spring,&c,sizeof c);
                        if(!rc)t.maxFactor=std::max({t.maxFactor,std::abs(c.constant-q.position_rhs),
                          std::abs(c.unbiased-q.velocity_rhs),std::abs(c.inverse_diagonal-q.inverse_diagonal),std::abs(c.cfm-q.cfm)});
                        t.coeff&=rc==0&&t.maxFactor==0;
                    }
                    rows<<serial<<','<<i<<','<<r.origin[i]<<','<<r.index[i];
                    rowOut(r.prepared[i]);rows<<','<<q.response<<','<<q.initial_speed<<','<<q.position_rhs<<','<<q.velocity_rhs<<','<<q.inverse_diagonal<<','<<q.cfm<<','<<q.lower<<','<<q.upper<<','<<q.position_impulse<<','<<q.velocity_impulse<<','<<rc<<','<<c.constant<<','<<c.unbiased<<','<<c.inverse_diagonal<<','<<c.cfm<<'\n';
                }
                if(r.snapshot_valid)for(unsigned k=0;k<r.source_count;++k)
                    t.maxTranspose=std::max({t.maxTranspose,std::abs(lp[k]-r.source_position[k]),std::abs(lv[k]-r.source_velocity[k])});
            }
        }
        cases<<serial<<','<<group<<','<<name<<','<<x.desc.preprocessing<<','<<h<<','<<vx<<','<<t.pre<<','<<t.raw<<','<<t.set<<','<<t.step<<','<<t.live<<','<<t.n<<','<<t.m<<','<<t.omitted<<','<<t.position<<','<<t.velocity<<','<<t.snapshot<<','<<t.feedback<<','<<t.model<<','<<t.plan<<','<<t.coeff<<','<<t.maxResponse<<','<<t.maxFactor<<','<<t.maxTranspose<<','<<t.vx<<','<<t.wx<<','<<t.force<<','<<t.torque<<','<<t.h<<','<<t.h2<<','<<t.message<<','<<x.desc.extended_limits<<','<<int(seeded)<<'\n';
        return t;
    }
};

void compareWidth(Scene& world,const char* path){
    void* so=dlopen(path,RTLD_NOW|RTLD_LOCAL);if(!so)throw std::runtime_error(dlerror());
    auto query=reinterpret_cast<D6BQueryFn>(dlsym(so,D6B_ENTRY));CHECK(query);
    D6BApiV2 f{};OK(query(D6B_ABI_V2,sizeof f,&f));
    for(unsigned axis=0;axis<3;++axis)for(float center:{-.25f,0.f,.25f}){
        D6InputV1 x{};OK(f.defaults(D6B_LIMIT,axis,&x,sizeof x));
        auto& a=x.desc.axis[axis];a.lower=a.upper=center;
        x.body[1].p=axis==0?D6Vec3{center,0,0}:axis==1?D6Vec3{0,center,0}:D6Vec3{0,0,center};
        D6BatchV1 old{},hard{},soft{};old.count=77;auto marker=old;
        D6InputV1 control=x;control.desc.axis[axis].lower=center-.25f;control.desc.axis[axis].upper=center+.25f;
        OK(f.prepare(D6B_LIMIT,axis,&control,sizeof control,&hard,sizeof hard,20));CHECK(hard.count==2);
        int rc=f.prepare(D6B_LIMIT,axis,&x,sizeof x,&old,sizeof old,20);
        CHECK(reject(rc)&&same(old,marker));
        OK(f.prepare(D6B_D6_DRIVE,0,&x,sizeof x,&hard,sizeof hard,20));CHECK(hard.count==2);
        CHECK(hard.rows[0].kind==D6_ROW_UPPER&&hard.rows[1].kind==D6_ROW_LOWER);
        auto label="axis"+std::to_string(axis)+"_"+std::to_string(center);
        auto vh=world.run("hard_"+label,"width",x,dt,0,true);
        x.desc.axis[axis].limit.stiffness=32;
        OK(f.prepare(D6B_D6_DRIVE,0,&x,sizeof x,&soft,sizeof soft,20));CHECK(soft.count==0);
        auto vs=world.run("soft_"+label,"width",x,dt,0,true);
        CHECK(vh.n==2&&vs.n==0&&vh.h==hash(hard.rows,2*sizeof(D6RowV1)));
        zwidth<<axis<<','<<center<<','<<rc<<','<<hard.count<<','<<soft.count<<','<<vh.step<<','<<vs.step<<','<<vh.live<<','<<vs.live<<'\n';
    }
    CHECK(!dlclose(so));
}
void extra(){
    Scene z;
    for(int m=0;m<4;++m)for(float scale:{.125f,1.f,32.f})for(int kind=0;kind<3;++kind){
        auto x=base;auto& d=x.desc;d.preprocessing=m;
        d.mass_scale={scale,.5f,2.f,scale};d.frame[0].p={.125f,.25f,.0625f};d.frame[1].p={-.25f,.125f,.375f};
        x.body[1].p={.25f,.5f,-.25f};
        if(kind==0){for(auto& a:d.axis)a.motion=D6_LOCKED;d.angular_locked=7;}
        if(kind==1){d.angular_config=D6_SLERP;d.slerp={40,3,2,1,1};d.angular_velocity={1,-2,3};d.axis[0].motion=D6_LOCKED;}
        if(kind==2){d.angular_limited=1;d.axis[0].motion=D6_LIMITED;d.axis[1].motion=D6_LOCKED;d.axis[2].drive={20,3,4,0,1};}
        z.run("plan_"+std::to_string(m)+"_"+std::to_string(scale)+"_"+std::to_string(kind),"plans",x,dt,0,true);
    }
    for(float mass:{.25f,1.f,4.f}){
        Scene body(1,0,mass);
        for(int ang:{0,1})for(unsigned accel:{0,1})for(unsigned force:{0,1})for(unsigned out:{0,1})
        for(float h:{dt,dt*2})for(int sign:{-1,1})for(float scale:{.5f,1.f}){
            auto x=base;auto& d=x.desc;
            d.limits_are_forces=force;d.mass_scale.linear1=d.mass_scale.angular1=scale;
            D6Drive motor{32,4,force?2.f:2.f*h,accel,out};
            if(ang){d.angular_config=D6_SWING_TWIST;d.twist=motor;d.angular_velocity.x=sign*2.f;}
            else{d.axis[0].drive=motor;d.axis[0].target_velocity=sign*2.f;}
            auto name=std::to_string(mass)+"_"+std::to_string(ang)+"_"+std::to_string(accel)+"_"+std::to_string(force)+"_"+std::to_string(out)+"_"+std::to_string(sign)+"_"+std::to_string(scale)+"_"+std::to_string(h);
            body.run(name,"units",x,h,0,true);
        }
    }
    for(int sign:{-1,1})for(float speed:{.5f,1.f,1.5f}){
        auto x=base;auto& a=x.desc.axis[0];a.motion=D6_LIMITED;
        a.lower=-.25f;a.upper=.25f;a.limit={0,0,.5f,1.f};
        x.body[1].p.x=sign*.25f;
        z.run("rebound_"+std::to_string(sign)+"_"+std::to_string(speed),"bounce",x,dt,sign*speed,true);
    }
    for(int type=0;type<=3;++type){
        Scene holder(type,type==3?D6O_KINEMATIC_ANCHORS|D6O_ISLANDS:0);
        for(int direction:{-1,1}){
            auto x=base;x.desc.axis[0].motion=D6_LOCKED;
            if(type!=1)x.body[0].p={1,2,3};
            x.body[1].p=x.body[0].p;x.body[1].p.x+=direction*.125f;
            x.desc.frame[0].p={.125f,.25f,0};x.desc.frame[1].p={.125f,.125f,0};
            holder.run("type_"+std::to_string(type)+"_"+std::to_string(direction),"anchor",x,dt,.5f,true);
        }
    }
    for(float scale:{0.f,1e-8f,1e-6f,1.f})for(unsigned allow:{0,1})for(unsigned tiny:{0,1})for(int kind=0;kind<3;++kind){
        auto x=base;auto& d=x.desc;d.allow_small_scaled_response=allow;d.allow_small_spring=tiny;
        d.mass_scale={scale,scale,scale,scale};
        if(kind==0)d.axis[0].motion=D6_LOCKED;
        else d.axis[0].drive={kind==1?1.e-12f:0.f,kind==2?1.e-12f:0.f,1.f,0,1};
        Scene actual;
        actual.run("tiny_"+std::to_string(serial),"small",x,dt,0,true);
    }
    for(unsigned omit:{0,1})for(float e:{0.f,.125f})for(unsigned a:{0,1}){
        Scene actual;
        auto x=base;auto& d=x.desc;d.omit_zero_equalities=omit;
        d.mass_scale={0,0,0,0};x.body[1].p.x=e;d.axis[0].motion=a?D6_LIMITED:D6_LOCKED;
        actual.run("zero_"+std::to_string(serial),"omit",x,dt,0,true);
    }
    {
        Scene bad;auto x=base;x.desc.extended_limits=1;x.desc.angular_limited=1;
        auto re=bad.run("missing_cover","missing_seed",x);
        CHECK(re.step==D6_SOURCE_REJECTED&&re.message.find("explicit initial quaternion")!=std::string::npos);
        D6Quat wrong[2]={{0,0,0,1},{1,0,0,0}};
        CHECK(reject(o.control(bad.w,11,D6O_SET_QUAT,wrong,2))&&!bad.get().quaternion_valid);
    }
    for(int sign:{-1,1})for(float delta:{-.01f,.01f}){
        Scene actual;
        auto x=base;auto& d=x.desc;
        d.angular_limited=1;d.extended_limits=1;d.twist_lower=-5.f;d.twist_upper=5.f;
        float theta=sign*(3.14159265f+delta)*.5f;
        x.body[1].q={std::sin(theta),0,0,std::cos(theta)};
        actual.run("signed_"+std::to_string(serial),"signed",x,dt,0,false);
    }
}
}
int main(int argc,char** argv)try{
    CHECK(argc==3);
    cases.open("cases.csv");rows.open("rows.csv");zwidth.open("zero_width.csv");domain.open("domain.csv");
    cases<<std::setprecision(9)<<"id,group,name,prep,dt,initial_vx,preview,raw,set,step,live,source_count,count,omit,position_phases,velocity_phases,snapshot,feedback,model,plan,coeff,max_response_diff,max_coeff_diff,max_transpose_diff,vx,wx,fx,tx,expected_hash,actual_hash,error,extended,seeded\n";
    rows<<std::setprecision(9)<<"id,row,origin,index,kind,axis,flags,hint,l0x,l0y,l0z,a0x,a0y,a0z,l1x,l1y,l1z,a1x,a1y,a1z,error,target,min,max,mod0,mod1,response,initial_speed,position_rhs,velocity_rhs,inverse_diagonal,cfm,lower,upper,position_impulse,velocity_impulse,oracle_rc,oracle_position,oracle_velocity,oracle_inverse,oracle_cfm\n";
    zwidth<<"axis,center,old_rc,hard,soft,hard_step,soft_step,hard_live,soft_live\n";
    domain<<"name,accept,preview,set,revision_before,revision_after\n";
    OK(d6x_query(version,sizeof api,&api));OK(api.open(argv[1],std::strlen(argv[1]),&mod));
    OK(api.acquire(mod,D6X_ADVANCED,&sess));OK(api.defaults(sess,&base,sizeof base));
    OK(api.extension(sess,D6X_EXT_ORIGINAL,version,sizeof o,&o));
    OK(api.extension(sess,D6X_EXT_POLICY,version,sizeof pol,&pol));
    OK(api.extension(sess,D6U_EXT_PARAMETERS,version,sizeof u,&u));
    {Scene t(1,D6O_ISLANDS);t.atomic();}std::cout<<"domain OK"<<std::endl;
    {Scene t;compareWidth(t,argv[2]);}std::cout<<"width OK"<<std::endl;
    {Scene t;corpus::matrix(base,[&](const auto& name,const auto& x,bool ok){CHECK(ok);t.run(name,"axes",x);});}
    std::cout<<"axes OK"<<std::endl;
    edgeCases(base,[&](const std::string& name,const auto& x,bool ok){
        Scene t;
        if(name=="invalid_com_rotation"){
            auto invalid=x;D6BatchV1 raw{};
            CHECK(reject(api.prepare(sess,&invalid,sizeof invalid,&raw,sizeof raw,20)));
            D6OChange q{};q.version=version;q.size=sizeof q;q.id=2;q.action=D6O_POSE;q.pose=x.body[1];
            auto old=t.state(2);CHECK(reject(o.change(t.w,&q,sizeof q))&&same(old,t.state(2)));
            std::cout<<"invalid_com_rotation REJECT"<<std::endl;return;
        }
        auto v=t.run(name,ok?"edges":"invalid",x);
        if(!ok)CHECK(reject(v.pre)&&reject(v.set));
    });
    std::cout<<"edges OK"<<std::endl;
    extra();
    OK(api.release(sess));OK(api.close(mod));OK(api.can_unload());
    cases.flush();rows.flush();domain.flush();zwidth.flush();CHECK(cases&&rows&&domain&&zwidth);
    std::cout<<"D6O COMPLETE samples="<<serial<<std::endl;return 0;
}catch(const std::exception& e){std::cerr<<"FAILED case "<<current<<" : "<<e.what()<<std::endl;return 1;}
