#include <d6j/host.h>
#include <cfenv>
#include <cmath>
#include <cstring>
#include <limits>
#include <iostream>
#include <stdexcept>
#define CHECK(x) do{if(!(x))throw std::runtime_error(std::to_string(__LINE__)+" "+#x);}while(0)
int main(int argc,char** argv)try{
    CHECK(argc==2);
    D6XApiV2 api{};D6XHandle module=0,session=0;
    CHECK(d6x_host_query(D6X_ABI_V2,sizeof api,&api)==D6_OK);
    CHECK(api.open(argv[1],std::strlen(argv[1]),&module)==D6_OK);
    CHECK(api.acquire(module,D6X_ADVANCED,&session)==D6_OK);
    D6JHostV2 e{};
    CHECK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof e,&e)==D6_OK);
    for(unsigned p=1;p<=(e.scalar_bytes==4?1u:3u);++p){
        const double ulp=std::ldexp(1.,p==1?-23:-52);
        D6JInputV2 x{};
        x.version=D6J_ABI_V2;x.size=sizeof x;x.policy=p;x.mode=D6R_NATIVE;x.movable=1;
        x.scale[0]=x.scale[1]=1;x.inverse_diagonal=1;x.linear[0][0]=1;
        x.linear_factor[0][0]=x.inv_mass[0][0]=1;
        x.previous=1;x.lower=-2;x.upper=1;x.rhs=ulp/2;
        D6JResultV2 y{};
        auto eval=[&](){CHECK(e.evaluate(&x,sizeof x,&y,sizeof y)==D6_OK);};
        auto reject=[&](D6Status status){
            auto last=y;CHECK(e.evaluate(&x,sizeof x,&y,sizeof y)==status && !std::memcmp(&last,&y,sizeof y));};
        eval();
        CHECK(!y.clamp && y.candidate==1 && y.stored_delta==0 && y.applied==ulp/2 && y.new_linear[0][0]==ulp/2);
        for(unsigned m:{D6R_STORED,D6R_SCALED}){
            x.mode=m;eval();CHECK(y.raw==ulp/2 && !y.clamp && !y.applied && !y.new_linear[0][0]);
        }
        x.mode=D6R_NATIVE;x.rhs=ulp;eval();CHECK(y.clamp==2 && !y.applied);
        x.previous=-2;x.rhs=-2*ulp;eval();CHECK(y.clamp==1 && !y.applied);
        x.previous=0;x.rhs=p==1?double(std::numeric_limits<float>::denorm_min()):std::numeric_limits<double>::denorm_min();
        eval();CHECK(y.applied==x.rhs && y.new_linear[0][0]==x.rhs);
        x.rhs=1;x.cfm=1+ulp;x.previous=1-ulp;
        eval();CHECK(y.cfm_term==1 && !y.begin); // A fused multiply/subtract would produce ulp squared.
        x.rhs=1;x.cfm=0;x.previous=0;x.upper=1-ulp/4;
        if(p==1){
            eval();CHECK(y.clamp==2 && y.stored==1-ulp/2);
            x.lower=x.upper;reject(D6_INVALID);
            x.upper=1;x.lower=-2;
        }
        x.rhs=p==1?double(std::numeric_limits<float>::max()):std::numeric_limits<double>::max();
        x.previous=x.rhs;reject(D6_INVALID);
        x.previous=0;x.rhs=0;
        auto mode=std::fegetround();CHECK(mode==FE_TONEAREST);
        CHECK(!std::fesetround(FE_DOWNWARD));reject(D6_UNSUPPORTED);
        CHECK(std::fegetround()==FE_DOWNWARD && !std::fesetround(mode));
        std::cout<<"FP6 EDGE PASS policy="<<p<<" host="<<e.scalar_bytes<<'\n';
    }
    CHECK(api.release(session)==D6_OK && api.close(module)==D6_OK);
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
