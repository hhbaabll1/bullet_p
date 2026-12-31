// Cross-process binary32 oracle and an independent typed, scalar binary64 oracle.
// Usage: fp6vector_<width> /absolute/libD6Build.so.2 /path/to/vector_reference.csv
// Generate that CSV with the ORIGINAL project's vector_reference executable.
#include <d6j/host.h>
#include <d6r/host.h>
#include <d6x/host.hpp>
#include <LinearMath/btScalar.h>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
constexpr int count=2048;
D6JHostV2 j{};
void check(bool ok,const char* message){
    if(!ok)throw std::runtime_error(message);
}
void same(double got,double want,int width,int mode,int n,int field,const char* origin){
    if(!std::isfinite(got) || !std::isfinite(want) || std::memcmp(&got,&want,sizeof got)){
        std::fprintf(stderr,"%s mismatch width=%d mode=%d sample=%d field=%d got=%a expected=%a\n",
                     origin,width,mode,n,field,got,want);
        throw std::runtime_error("bit check");
    }
}
using Values=std::array<double,14>;
using Steps=std::array<double,10>;
Values readOriginal(std::istream& f,int mode,int n){
    std::string line;
    check(bool(std::getline(f,line)),"reference ended early");
    if(!line.empty() && line.back()=='\r')line.pop_back();
    const auto key=std::to_string(mode)+","+std::to_string(n)+",";
    check(line.compare(0,key.size(),key)==0,"wrong reference sample");
    const char* p=line.c_str()+key.size();
    Values v{};
    for(size_t k=0;k<v.size();++k){
        char* end=nullptr;
        v[k]=std::strtod(p,&end);
        const bool final=k+1==v.size();
        check(end!=p && *end==(final?'\0':','),"invalid reference value");
        p=final?end:end+1;
    }
    return v;
}
// Same xorshift stream, call order, corner cases and scale sequence as row-v2/tests/vector.cpp.
// Populate the ABI directly so that both input widths can run on one double host.
template<class T> struct Input {
    uint32_t seed=0x29c36d8bU;
    T rnd(){
        seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;
        return T(int(seed&65535)-32768)/T(32768);
    }
    void vec(double* v,T factor=T(1)){
        for(int i=0;i<3;++i)v[i]=rnd()*factor;
    }
    D6JInputV2 next(int mode,int n){
        D6JInputV2 x{};
        x.version=D6X_ABI_V2;x.size=sizeof x;
        x.policy=sizeof(T)==4?D6J_SOURCE32:D6J_HOST64;
        x.mode=mode;x.movable=3;
        const T magnitude=std::ldexp(T(1),n%23-11);
        for(int k=0;k<2;++k){
            const T inv=T(k?.5:.25)+std::abs(rnd());
            for(int i=0;i<3;++i){
                x.linear_factor[k][i]=x.angular_factor[k][i]=1;
                x.inv_mass[k][i]=inv;
            }
        }
        vec(x.delta_linear[0],magnitude);vec(x.delta_angular[0],magnitude);
        vec(x.delta_linear[1],T(1)/magnitude);vec(x.delta_angular[1],T(1)/magnitude);
        vec(x.linear[0]);vec(x.linear[1]);vec(x.angular[0]);vec(x.angular[1]);
        vec(x.angular_component[0],T(.375));vec(x.angular_component[1],T(1.875));
        x.previous=rnd();x.lower=n%5?-1:-4096;x.upper=n%5?2:4096;
        x.cfm=n%7?std::abs(rnd()):T(0);
        x.rhs=rnd()*T(2);x.inverse_diagonal=T(1)/T(31)+std::abs(rnd());
        const T scales[]={1,0,T(.1f),T(1.75),T(0x1p-65),T(0x1p-28),T(3.25),T(.375)};
        x.scale[0]=mode==D6R_SCALED?scales[n%8]:T(1);
        x.scale[1]=mode==D6R_SCALED?scales[(n/8)%8]:T(1);
        if(n<16){
            for(int k=0;k<2;++k)for(int i=0;i<3;++i){
                x.inv_mass[k][i]=1;
                x.delta_linear[k][i]=x.delta_angular[k][i]=0;
                x.linear[k][i]=i?0:(k?-1:1);
            }
            x.cfm=0;x.inverse_diagonal=1;x.lower=-2;x.upper=2;
            const T sign=n%2?-1:1;
            x.previous=sign*(n==4||n==5?2:1);
            x.rhs=sign*(n<2?std::ldexp(T(1),-std::numeric_limits<T>::digits-1):
                             n<6?T(4):T(-.25));
            if(n<6)x.scale[0]=x.scale[1]=1;
        }
        return x;
    }
};
template<class T> T dot(const double* a,const double* b){
    T result=T(a[0])*T(b[0]);
    result+=T(a[1])*T(b[1]);
    result+=T(a[2])*T(b[2]);
    return result;
}
// Independent numerical model. Keep A and B separate even when one is zero.
// This translation unit is built with -ffp-contract=off.
template<class T> void oracle(const D6JInputV2& x,Steps& trace,Values& out){
    const T prev=T(x.previous),diag=T(x.inverse_diagonal);
    const T d0=dot<T>(x.linear[0],x.delta_linear[0])+dot<T>(x.angular[0],x.delta_angular[0]);
    const T d1=dot<T>(x.linear[1],x.delta_linear[1])+dot<T>(x.angular[1],x.delta_angular[1]);
    const T start=T(x.rhs)-prev*T(x.cfm);
    const T proj0=d0*diag,proj1=d1*diag;
    const T after0=start-proj0;
    const T raw=after0-proj1;
    const T sum=prev+raw;
    const bool upper=sum>T(x.upper),lower=sum<T(x.lower);
    const T total=upper?T(x.upper):(lower?T(x.lower):sum);
    const T difference=total-prev;
    const T applied=x.mode==D6R_NATIVE && !upper && !lower?raw:difference;
    trace={start,d0,d1,proj0,proj1,after0,raw,sum,applied,difference};
    out[0]=total;
    out[1]=x.mode==D6R_SCALED ? applied/diag : T(applied*(1.0/diag));
    for(int k=0;k<2;++k)for(int i=0;i<3;++i){
        const T linear=T(x.linear[k][i])*T(x.inv_mass[k][i])*T(x.scale[k]);
        out[2+6*k+i]=T(x.delta_linear[k][i])+linear*applied;
        out[5+6*k+i]=T(x.delta_angular[k][i])+T(x.angular_component[k][i])*applied;
    }
}
template<class T> void test(std::istream* original){
    unsigned nativeRounding=0;
    for(int mode=D6R_NATIVE;mode<=D6R_SCALED;++mode){
        Input<T> rng;
        for(int n=0;n<count;++n){
            const D6JInputV2 x=rng.next(mode,n);
            D6JResultV2 y{};
            const auto rc=j.evaluate(&x,sizeof x,&y,sizeof y);
            if(rc!=D6_OK){
                std::fprintf(stderr,"evaluate status=%d width=%zu mode=%d sample=%d\n",int(rc),sizeof(T),mode,n);
                throw std::runtime_error("evaluate");
            }
            const Steps actual={y.begin,y.dot[0],y.dot[1],y.mul[0],y.mul[1],y.sub_a,y.raw,y.candidate,y.applied,y.stored_delta};
            Values observed{};
            observed[0]=y.stored;observed[1]=y.residual;
            for(int k=0;k<2;++k)for(int i=0;i<3;++i){
                observed[2+6*k+i]=y.new_linear[k][i];
                observed[5+6*k+i]=y.new_angular[k][i];
            }
            if(original){
                const Values direct=readOriginal(*original,mode,n);
                for(size_t i=0;i<direct.size();++i)same(observed[i],direct[i],sizeof(T),mode,n,int(i),"original");
            }
            Values expected{};
            Steps reference{};
            oracle<T>(x,reference,expected);
            for(size_t i=0;i<expected.size();++i)same(observed[i],expected[i],sizeof(T),mode,n,int(i),"result");
            for(size_t i=0;i<reference.size();++i)same(actual[i],reference[i],sizeof(T),mode,n,int(i),"step");
            if(y.applied!=y.stored_delta){
                check(mode==D6R_NATIVE,"non-native applied raw delta");
                ++nativeRounding;
            }
            if(n<2)check(y.stored==x.previous && (y.applied!=0)==(mode==D6R_NATIVE),"sub-ulp mode distinction");
        }
    }
    check(nativeRounding>=2,"missing native rounding cases");
    std::printf("FP6 VECTOR PASS host=%zu arithmetic=%zu modes=3 rows=%d original_fields=%d result_fields=%d intermediate_fields=%d raw_vs_stored=%u\n",
                sizeof(btScalar),sizeof(T),3*count,original?42*count:0,42*count,30*count,nativeRounding);
}
}
int main(int argc,char** argv){
    if(argc!=3)return 2;
    D6XApiV2 api{};D6XHandle module=0,session=0;
    int status=0;
    try{
        check(!d6x_host_query(D6X_ABI_V2,sizeof api,&api),"query");
        check(!api.open(argv[1],std::strlen(argv[1]),&module),"open");
        check(!api.acquire(module,D6X_ADVANCED,&session),"acquire");
        check(!api.extension(session,D6J_EXT_HOST,D6X_ABI_V2,sizeof j,&j),"extension");
        std::ifstream f(argv[2]);
        std::string header;
        check(bool(std::getline(f,header)),"missing reference");
        if(!header.empty() && header.back()=='\r')header.pop_back();
        check(header=="mode,sample,total,residual,ax,ay,az,awx,awy,awz,bx,by,bz,bwx,bwy,bwz","reference header");
        test<float>(&f);
        check(f.peek()==std::char_traits<char>::eof() && !f.bad(),"trailing reference data");
        if(sizeof(btScalar)==8)test<double>(nullptr);
        else{
            const auto x=Input<double>{}.next(D6R_NATIVE,0);
            D6JResultV2 y{};y.stored=17;
            check(j.evaluate(&x,sizeof x,&y,sizeof y)==D6_UNSUPPORTED && y.stored==17,"float must reject HOST64");
        }
    }catch(const std::exception& e){
        std::fprintf(stderr,"FP6 vector: %s\n",e.what());status=1;
    }
    if(session && api.release(session))return 3;
    if(module && api.close(module))return 4;
    return status;
}
