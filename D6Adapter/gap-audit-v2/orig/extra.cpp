// Additional evidence only. Do not replace any rejected rows in the primary run.
#define main originalCorpus
#include "worker.cpp"
#undef main
namespace {
D6OResult advance(Scene& x,int n=1,float h=dt){
    D6OStep f{version,sizeof f,n*h,h,n,0};D6OStats s{};
    OK(o.step(x.w,&f,sizeof f,&s,sizeof s));
    CHECK(s.completed==unsigned(n)&&s.requested==n&&s.position_phases==unsigned(n)&&s.velocity_phases==unsigned(n));
    auto r=x.get();CHECK(r.rows_valid&&r.snapshot_valid);return r;
}
void set(Scene& x,const D6DescV1& d){OK(u.set_parameters(x.w,11,&d,sizeof d));}
D6Quat spin(float a){return {std::sin(a*.5f),0,0,std::cos(a*.5f)};}
float dot(D6Quat a,D6Quat b){return a.x*b.x+a.y*b.y+a.z*b.z+a.w*b.w;}
void covers(){
    current="C05";
    std::ofstream f("cover.csv");
    f<<std::setprecision(9)<<"direction,sign,step,qx,qw,previous_dot,restore,continuous,speed\n";
    for(int direction:{-1,1})for(int sign:{-1,1}){
        Scene x(1);
        auto pose=base.body[1];
        pose.q=spin(direction*(3.14159265f-.0625f));
        bodyChange(x.w,2,D6O_POSE,pose);
        bodyChange(x.w,2,D6O_VELOCITY,{},{},{direction*2.f,0,0});
        auto d=base.desc;d.angular_limited=1;d.extended_limits=1;
        d.twist_lower=-6.f;d.twist_upper=6.f;set(x,d);
        D6Quat seed[2]={{0,0,0,1},{pose.q.x*sign,0,0,pose.q.w*sign}};
        OK(o.control(x.w,11,D6O_SET_QUAT,seed,2));
        auto before=seed[1];int changes=0;
        for(int i=0;i<10;++i){
            auto r=advance(x);CHECK(r.quaternion_valid&&r.count==2);
            auto q=r.quaternion[1];float dp=dot(before,q);CHECK(dp>.99f);
            if((q.w<0)!=(before.w<0))++changes;
            auto y=x.state(2);
            CHECK(std::abs(dot(y.pose.q,q))>.99999f);
            if(i==2||i==6){
                auto wrong=seed[1];wrong={0,0,1,0};
                D6Quat bad[2]={{0,0,0,1},wrong};
                CHECK(reject(o.control(x.w,11,D6O_SET_QUAT,bad,2)));
                OK(o.control(x.w,11,D6O_CLEAR_QUAT,nullptr,0));
                CHECK(!x.get().quaternion_valid);
                OK(o.control(x.w,11,D6O_SET_QUAT,r.quaternion,2));
                auto y2=x.get();
                CHECK(y2.quaternion_valid&&same(y2.quaternion[1],q));
            }
            f<<direction<<','<<sign<<','<<i<<','<<q.x<<','<<q.w<<','<<dp<<','<<(i==2||i==6)<<','<<changes<<','<<y.angular.x<<'\n';
            before=q;
        }
        CHECK(changes==1);
    }
}
void keepAndDrop(){
    current="P05";
    std::ofstream f("compact.csv");f<<"mode,fixture,compact,active,omitted,regular_rows,last_class,worker_kept,source_index_mask\n";
    D6MetricV1 m{};m.inverse_mass[1]=1;m.local[1]={1,1,1};
    m.root[1][0]=m.inertia[1][0]={1,0,0};m.root[1][1]=m.inertia[1][1]={0,1,0};m.root[1][2]=m.inertia[1][2]={0,0,1};
    for(unsigned mode=0;mode<4;++mode)for(unsigned omit:{0,1}){
        Scene x(1);auto d=base.desc;d.preprocessing=mode;d.omit_zero_equalities=omit;
        for(auto& a:d.axis)a.motion=D6_LOCKED;
        set(x,d);auto live=advance(x);CHECK(live.count==3&&live.omitted==0);
        D6InputV1 in=base;in.desc=d;
        D6BatchV1 b{};OK(api.prepare(sess,&in,sizeof in,&b,sizeof b,20));
        CHECK(b.count==3&&live.source_count==b.count&&!std::memcmp(b.rows,live.source,b.count*sizeof(D6RowV1)));
        for(int fixture=0;fixture<5;++fixture){
            auto raw=b;auto& q=raw.rows[2];CHECK(q.kind==D6_ROW_LINEAR_LOCK);
            if(fixture==1)q.linear0=q.linear1={};
            if(fixture==2){q.linear0=q.linear1={};q.geometric_error=.125f;}
            if(fixture==3)q.linear0=q.linear1={2,0,0};
            if(fixture==4)q.linear0=q.linear1={1,1,0};
            D6PolicyPlanV1 plan{};OK(pol.transform(sess,&raw,sizeof raw,&m,sizeof m,mode,omit,d.limits_are_forces,&plan,sizeof plan));
            bool drop=omit&&(fixture==1||(fixture==3&&mode>=2));
            CHECK(plan.active.count==(drop?2u:3u)&&plan.omitted==(drop?4u:0u));
            if(fixture==2)CHECK(plan.classification[2]==D6_RESPONSE_INCONSISTENT);
            if(fixture==4&&mode>=2)CHECK(plan.classification[2]==D6_RESPONSE_EXACT_ZERO);
            unsigned mask=0,count=0;
            for(unsigned k=0;k<plan.active.count;++k){
                CHECK(plan.origin[k]>=0&&plan.origin[k]<3);mask|=1u<<plan.origin[k];
                count+=plan.classification[k]==D6_RESPONSE_REGULAR;
                if(!fixture){CHECK(same(plan.active.rows[k],live.prepared[k])&&plan.origin[k]==live.origin[k]);}
            }
            CHECK(mask==(drop?3u:7u));
            f<<mode<<','<<fixture<<','<<omit<<','<<plan.active.count<<','<<plan.omitted<<','<<count<<','<<plan.classification[plan.active.count-1]<<','<<(!fixture?int(live.count):-1)<<','<<mask<<'\n';
        }
    }
}
void elastic(){
    current="C23";std::ofstream f("elastic.csv");
    f<<std::setprecision(9)<<"angular,mass,scale,acceleration,target,dt,response,position_rhs,velocity_rhs,diagonal,cfm,lower,upper,impulse,speed,coefficient_exact\n";
    for(int angular:{0,1})for(float mass:{.25f,1.f,4.f})for(float scale:{.25f,1.f})for(int sign:{-1,1})for(float h:{dt,2*dt}){
        float velocity[2]{};float response=0;
        for(unsigned accel:{0,1}){
            Scene x(1,0,mass);auto d=base.desc;
            d.mass_scale.linear1=d.mass_scale.angular1=scale;
            D6Drive drive{16,4,100.f,accel,1};d.limits_are_forces=0;
            if(angular){d.angular_config=D6_SWING_TWIST;d.twist=drive;d.angular_velocity.x=sign;}
            else{d.axis[0].drive=drive;d.axis[0].target_velocity=sign;}
            set(x,d);auto r=advance(x,1,h);CHECK(r.count==1);
            auto& q=r.diag[0];response=q.response;
            CHECK(q.response>0&&std::abs(q.velocity_impulse)>0&&std::abs(q.velocity_impulse)<100);
            D6CoefficientsV1 c{};OK(pol.coefficients(sess,&r.prepared[0],sizeof(D6RowV1),h,q.response,q.initial_speed,0,&c,sizeof c));
            CHECK(c.constant==q.position_rhs&&c.unbiased==q.velocity_rhs&&c.cfm==q.cfm&&c.inverse_diagonal==q.inverse_diagonal);
            auto state=x.state(2);velocity[accel]=angular?state.angular.x:state.linear.x;
            f<<angular<<','<<mass<<','<<scale<<','<<accel<<','<<sign<<','<<h<<','<<q.response<<','<<q.position_rhs<<','<<q.velocity_rhs<<','<<q.inverse_diagonal<<','<<q.cfm<<','<<q.lower<<','<<q.upper<<','<<q.velocity_impulse<<','<<velocity[accel]<<",1\n";
        }
        CHECK((response==1)==(velocity[0]==velocity[1]));
    }
}
void multistep(){
    current="C24";std::ofstream f("multi.csv");
    f<<std::setprecision(9)<<"angular,sign,dt,forces,step,impulse,bound,vx,wx,final_exact\n";
    for(int angular:{0,1})for(int sign:{-1,1})for(float h:{dt,2*dt}){
        D6OState compare{};D6OResult rows0{};
        for(unsigned forces:{0,1}){
            Scene group(1),steps(1);auto d=base.desc;d.limits_are_forces=forces;
            D6Drive motor{0,128,forces?1.f:h,0,1};
            if(angular){d.angular_config=D6_SWING_TWIST;d.twist=motor;d.angular_velocity.x=sign*16.f;}
            else{d.axis[0].drive=motor;d.axis[0].target_velocity=sign*16.f;}
            set(group,d);set(steps,d);auto rg=advance(group,3,h);
            D6OResult r{};
            for(int j=0;j<3;++j){
                r=advance(steps,1,h);CHECK(r.count==1&&r.diag[0].upper==h&&r.diag[0].lower==-h);
                CHECK(std::abs(r.diag[0].velocity_impulse)==h);
                auto y=steps.state(2);
                f<<angular<<','<<sign<<','<<h<<','<<forces<<','<<j<<','<<r.diag[0].velocity_impulse<<','<<r.diag[0].upper<<','<<y.linear.x<<','<<y.angular.x<<','<<(j==2)<<'\n';
            }
            auto z=group.state(2),s=steps.state(2);
            CHECK(same(z.linear,s.linear)&&same(z.angular,s.angular)&&same(z.pose,s.pose)&&same(rg.diag[0],r.diag[0]));
            if(!forces){compare=z;rows0=rg;}
            else CHECK(same(z.linear,compare.linear)&&same(z.angular,compare.angular)&&same(z.pose,compare.pose)&&same(rows0.diag[0],rg.diag[0]));
        }
    }
}
}
int main(int argc,char** argv)try{
    CHECK(argc==2);
    OK(d6x_query(version,sizeof api,&api));OK(api.open(argv[1],std::strlen(argv[1]),&mod));
    OK(api.acquire(mod,D6X_ADVANCED,&sess));OK(api.defaults(sess,&base,sizeof base));
    OK(api.extension(sess,D6X_EXT_ORIGINAL,version,sizeof o,&o));
    OK(api.extension(sess,D6X_EXT_POLICY,version,sizeof pol,&pol));
    OK(api.extension(sess,D6U_EXT_PARAMETERS,version,sizeof u,&u));
    keepAndDrop();std::cout<<"P05 real=8 policy=40"<<std::endl;
    elastic();std::cout<<"C23 unsaturated=96"<<std::endl;
    multistep();std::cout<<"C24 grouped=16 individual=48"<<std::endl;
    covers();std::cout<<"C05 cover=40 restored=8"<<std::endl;
    OK(api.release(sess));OK(api.close(mod));OK(api.can_unload());
    std::cout<<"D6O EXTRA PASS"<<std::endl;return 0;
}catch(const std::exception& e){std::cerr<<"FAILED case "<<current<<" : "<<e.what()<<std::endl;return 1;}
