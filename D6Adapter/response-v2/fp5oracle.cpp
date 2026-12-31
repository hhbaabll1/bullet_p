// Independent binary80 reference. This translation unit uses only the public
// API. It never calls the embedded source policy or its projection helpers.
#include <d6e/host.h>
#include <d6x/host.hpp>
#include <LinearMath/btScalar.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using Real=long double;
static_assert(std::numeric_limits<Real>::digits>53,"extended precision required");
D6EHostV2 ext{};
unsigned accepted=0,rejected=0,fields=0;
Real worst=0;
void need(bool ok,const std::string& what) {
    if(!ok)throw std::runtime_error(what);
}

struct Truth {
    Real response=0,unscaled=0,inverse_diagonal=0,position_rhs=0,velocity_rhs=0,cfm=0,lower=0,upper=0;
};
Truth reference(const D6EInputV2& x) {
    Truth y;
    const auto& r=x.row;
    const auto& m=x.scale;
    const Real h=x.dt, u=x.speed, gap=r.geometric_error;
    for(unsigned k=0;k<2;++k) {
        const auto lin=k?r.linear1:r.linear0, rot=k?r.angular1:r.angular0;
        const Real l[]={lin.x,lin.y,lin.z}, a[]={rot.x,rot.y,rot.z};
        Real translation=0,rotation=0;
        // Symmetric quadratic form using the upper triangle (no shared G code).
        for(int i=0;i<3;++i) {
            translation+=l[i]*l[i]*x.inverse_mass[k];
            rotation+=a[i]*a[i]*x.inverse_inertia[k][i][i];
            for(int j=i+1;j<3;++j)rotation+=2*a[i]*a[j]*x.inverse_inertia[k][i][j];
        }
        y.unscaled+=translation+rotation;
        y.response+=translation*(k?m.linear1:m.linear0)+rotation*(k?m.angular1:m.angular0);
    }
    const Real f=x.limits_are_forces && (r.flags&D6_DRIVE_LIMIT)?h:1.L;
    y.lower=f*r.min_impulse;
    y.upper=f*r.max_impulse;
    const Real R=y.response;
    if(r.flags&D6_SPRING) {
        // Implicit Euler in effective-mass form. A velocity drive uses damping
        // on the velocity error and stiffness on the predicted displacement.
        const Real k=r.mod0,d=r.mod1;
        const Real kdt=h*k, c=d+kdt;
        const Real inertia=(r.flags&D6_ACCELERATION)?R:1.L;
        const Real denom=inertia+h*c*R;
        y.inverse_diagonal=h*c/denom;
        y.cfm=inertia/denom;
        y.position_rhs=y.velocity_rhs=h*(d*(Real(r.velocity_target)-u)-k*(gap+h*u))/denom;
    } else {
        y.inverse_diagonal=1/R;
        const bool rebound=(r.flags&D6_RESTITUTION) && u<-Real(r.mod1) && r.mod0>0 && gap<=0;
        const Real correction=rebound?-u*r.mod0:-gap/h;
        y.position_rhs=(correction-u)/R;
        y.velocity_rhs=((rebound || (r.flags&D6_KEEP_BIAS))?correction-u:-u)/R;
    }
    return y;
}
void compare(const char* field,double actual,Real expected) {
    const Real scale=std::max(std::fabs(expected),Real(1e-260L));
    const Real rel=std::fabs(Real(actual)-expected)/scale;
    if(!std::isfinite(actual) || rel>64*std::numeric_limits<double>::epsilon()) {
        std::cerr<<"field="<<field<<" got="<<std::setprecision(21)<<actual
                 <<" expected="<<expected<<" relative_error="<<rel<<'\n';
        throw std::runtime_error("independent coefficient comparison");
    }
    worst=std::max(worst,rel);++fields;
}
void yes(const std::string& name,const D6EInputV2& x) {
    D6EResultV2 v{};
    const auto rc=ext.evaluate(&x,sizeof x,&v,sizeof v);
    std::cout<<"positive "<<name<<" status="<<rc<<" response="<<v.response
             <<" base="<<v.unscaled<<" diagonal="<<v.inverse_diagonal
             <<" position="<<v.position_rhs<<" velocity="<<v.velocity_rhs
             <<" cfm="<<v.cfm<<" bounds=["<<v.lower<<","<<v.upper<<"]\n";
    need(rc==D6_OK && v.version==D6X_ABI_V2 && v.size==sizeof v,name);
    const auto ref=reference(x);
#define MATCH(F) compare(#F,v.F,ref.F)
    MATCH(response);MATCH(unscaled);MATCH(inverse_diagonal);MATCH(position_rhs);
    MATCH(velocity_rhs);MATCH(cfm);MATCH(lower);MATCH(upper);
#undef MATCH
    ++accepted;
}
void no(const std::string& name,const D6EInputV2& x,uint32_t ix=sizeof(D6EInputV2),
        uint32_t ox=sizeof(D6EResultV2),D6Status expected=-1) {
    D6EResultV2 v{};
    v.version=0x5a5a;v.size=987;v.response=17;v.upper=-19;
    unsigned char before[sizeof v];
    std::memcpy(before,&v,sizeof v);
    const auto rc=ext.evaluate(&x,ix,&v,ox);
    const bool unchanged=!std::memcmp(before,&v,sizeof v);
    std::cout<<"negative "<<name<<" status="<<rc<<" untouched="<<unchanged<<'\n';
    need(rc!=D6_OK && rc!=D6_INTERNAL && (expected<0 || rc==expected) && unchanged,name);
    ++rejected;
}
D6EInputV2 pair() {
    D6EInputV2 x{};
    x.version=D6X_ABI_V2;x.size=sizeof x;
    x.scale={1,1,1,1};x.dt=1./120.;x.speed=-3;
    x.inverse_mass[0]=.5;x.inverse_mass[1]=1;
    auto& r=x.row;
    r.linear0=r.linear1={1,0,0};r.axis=0;r.kind=D6_ROW_LINEAR_LOCK;
    r.solve_hint=2048;r.flags=D6_OUTPUT_FORCE;
    r.min_impulse=-25.25f;r.max_impulse=17.75f;
    return x;
}
D6EInputV2 mixed() {
    auto x=pair();
    const double lo=std::ldexp(1.,-31);
    x.inverse_mass[0]=.25+lo;x.inverse_mass[1]=1.75-lo*.5;
    x.dt=1./97.+lo;x.speed=-.875-lo;
    x.scale={.375f,2.5f,1.25f,.75f};
    auto& r=x.row;
    r.linear0={.75f,-.25f,.125f};r.linear1={-.5f,.125f,1.f};
    r.angular0={.3125f,-.875f,.625f};r.angular1={-.125f,.625f,.375f};
    r.geometric_error=-.0625f;
    // Rz(45 deg) and Rx(-45 deg) rotating distinct principal tensors.
    const double j[2][3][3]={{{1.5+lo,-.5,0},{-.5,1.5+lo,0},{0,0,4.-lo}},
                              {{.375+lo,0,0},{0,2.25,1.75-lo},{0,1.75-lo,2.25}}};
    std::memcpy(x.inverse_inertia,j,sizeof j);
    return x;
}
void exercise() {
    const auto simple=pair();
    if(sizeof(btScalar)==4) {
        no("unsupported-float",simple,sizeof simple,sizeof(D6EResultV2),D6_UNSUPPORTED);
        return;
    }
    yes("rhs-two-thirds",simple);
    auto x=mixed();
    yes("two-rotated-tensors",x);
    auto& r=x.row;
    r.flags|=D6_ANGULAR;r.kind=D6_ROW_ANGULAR_LOCK;
    r.linear0=r.linear1={0,0,0};
    yes("pure-angular",x);
    x=mixed();x.scale={0,1,1,0};
    yes("zero-one-linear-and-one-angular-scale",x);
    x=mixed();x.inverse_mass[1]=0;
    for(auto& row:x.inverse_inertia[1])for(auto& a:row)a=0;
    yes("world-endpoint",x);
    x=mixed();
    r.solve_hint=2049;r.kind=D6_ROW_UPPER;r.min_impulse=0;
    r.flags=D6_OUTPUT_FORCE|D6_RESTITUTION;r.mod0=.625f;r.mod1=.875f;
    // The speed differs from the bounce threshold only below float precision.
    yes("bounce-just-above",x);
    x.speed=-.875;
    yes("equal-threshold",x);
    r.flags|=D6_KEEP_BIAS;
    yes("unbiased-retains-correction",x);
    r.geometric_error=.03125f;x.speed=-2;
    yes("separating-gap-blocks-bounce",x);
    x=mixed();r.kind=D6_ROW_DRIVE;r.solve_hint=0;
    r.flags=D6_SPRING|D6_DRIVE_LIMIT|D6_OUTPUT_FORCE;
    r.mod0=281.125f;r.mod1=17.75f;r.velocity_target=.3125f;
    yes("force-spring-impulse-limit",x);
    x.limits_are_forces=1;
    yes("force-spring-force-limit",x);
    r.flags|=D6_ACCELERATION;
    yes("acceleration-spring-force-limit",x);
    for(int i=1;i<=24;++i) {
        x.dt=1./(31+i*7);x.speed=-.25-i/11.;
        x.inverse_mass[0]=1./(1+i*1.75);
        r.mod0=16.f*i;r.mod1=.25f*i;r.flags^=D6_ACCELERATION;
        yes("implicit-"+std::to_string(i),x);
    }
    x=pair();x.scale.linear0=x.scale.linear1=std::ldexp(1.f,-28);
    no("tiny-response-disabled",x);
    x.allow_small_scaled_response=1;
    yes("tiny-response",x);
    x=pair();r.kind=D6_ROW_DRIVE;r.solve_hint=0;r.flags=D6_SPRING|D6_DRIVE_LIMIT;
    r.mod1=std::ldexp(1.f,-20);
    no("tiny-spring-disabled",x);
    x.allow_small_spring=1;
    yes("tiny-spring",x);
    r.mod0=-1;no("negative-stiffness",x);
    x=simple;x.version=0;no("version",x);
    x=simple;x.reserved=1;no("reserved",x);
    no("short-input",simple,sizeof simple-1);
    no("short-output",simple,sizeof simple,sizeof(D6EResultV2)-1);
    x=simple;x.dt=0;no("dt-zero",x);
    x.dt=-.1;no("dt-negative",x);
    x.dt=std::numeric_limits<double>::quiet_NaN();no("dt-nan",x);
    x=simple;x.speed=std::numeric_limits<double>::infinity();no("infinite-speed",x);
    x=simple;x.inverse_mass[1]=-1;no("negative-mass",x);
    x=simple;x.inverse_mass[1]=std::nan("");no("nan-mass",x);
    x=mixed();x.inverse_inertia[0][1][0]=0;no("asymmetric-inertia",x);
    x=mixed();x.inverse_inertia[1][0][0]=-1;no("negative-inertia",x);
    x=mixed();x.inverse_inertia[0][1][0]=x.inverse_inertia[0][0][1]=2;no("indefinite-inertia",x);
    x=mixed();x.scale.angular1=-1;no("negative-scale",x);
    x=mixed();r.angular0.z=std::nanf("");no("nan-axis",x);
    x=simple;r.max_impulse=-34;no("reversed-limits",x);
    x=simple;x.inverse_mass[0]=x.inverse_mass[1]=0;no("zero-response",x);
}
}
int main(int argc,char** argv) {
    if(argc!=2)return 2;
    D6XApiV2 api{};D6XHandle module=0,session=0;
    int code=0;
    std::cout<<std::setprecision(17);
    try {
        need(d6x_host_query(D6X_ABI_V2,sizeof api,&api)==D6_OK,"query");
        need(api.open(argv[1],std::strlen(argv[1]),&module)==D6_OK,"open");
        need(api.acquire(module,D6X_ADVANCED,&session)==D6_OK,"acquire");
        need(api.extension(session,D6E_EXT_HOST,D6X_ABI_V2,sizeof ext,&ext)==D6_OK,"extension");
        exercise();
    }catch(const std::exception& e){
        std::cerr<<"EVALUATE FAIL "<<e.what()<<'\n';code=1;
    }
    if(session && api.release(session)!=D6_OK)return 3;
    if(module && api.close(module)!=D6_OK)return 4;
    if(!code)std::cout<<"EVALUATE PASS width="<<sizeof(btScalar)<<" accepted="<<accepted
                      <<" rejected="<<rejected<<" fields="<<fields<<" max_relative="<<worst<<'\n';
    return code;
}
