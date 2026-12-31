// The Step 1-3 one-axis CSV did not store the sign of transverse zero.
// Re-run the frozen executable with all three components and compare by bits.
#include <d6j/host.h>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <iostream>
#define CHECK(x) do{if(!(x))throw std::runtime_error(#x);}while(0)
int main(int argc,char** argv)try{
    CHECK(argc==3);
    D6XApiV2 api{};D6XHandle module=0,session=0;
    CHECK(d6x_host_query(D6X_ABI_V2,sizeof api,&api)==D6_OK);
    CHECK(api.open(argv[1],std::strlen(argv[1]),&module)==D6_OK);
    CHECK(api.acquire(module,D6X_ADVANCED,&session)==D6_OK);
    D6JHostV2 ext{};
    CHECK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof ext,&ext)==D6_OK);
    FILE* f=std::fopen(argv[2],"rb");CHECK(f);
    unsigned differences=0,negative=0,checks=0;
    for(int i=0;i<2240;++i){
        float buf[79];CHECK(std::fread(buf,sizeof(buf),1,f)==1);
        auto q=buf;
        D6JInputV2 x{};
        x.version=D6J_ABI_V2;x.size=sizeof x;x.policy=D6J_SOURCE32;x.mode=D6R_NATIVE;
        x.movable=unsigned(*q++);x.scale[0]=x.scale[1]=1;
        x.previous=*q++;x.rhs=*q++;x.cfm=*q++;x.inverse_diagonal=*q++;x.lower=*q++;x.upper=*q++;
        for(int k=0;k<2;++k)
            for(auto v:{x.linear[k],x.angular[k],x.inv_mass[k],x.angular_component[k],
                        x.linear_factor[k],x.angular_factor[k],x.delta_linear[k],x.delta_angular[k]})
                for(int d=0;d<3;++d)v[d]=*q++;
        CHECK(q==buf+55);
        D6JResultV2 y{};
        CHECK(ext.evaluate(&x,sizeof x,&y,sizeof y)==D6_OK);
        auto check=[&](double actual){
            double expect=*q++;
            if(std::memcmp(&actual,&expect,sizeof actual)!=0){
                if(differences<4)std::fprintf(stderr,"row=%d slot=%td actual=%a expected=%a\n",i,q-buf-56,actual,expect);
                ++differences;
            }
            if(expect==0 && std::signbit(expect))++negative;
            ++checks;
        };
        for(double v:{y.begin,y.dot[0],y.dot[1],y.mul[0],y.sub_a,y.mul[1],y.raw,y.candidate,y.stored,
                      y.applied,y.stored_delta,y.residual})check(v);
        for(int k=0;k<2;++k)for(auto v:{y.new_linear[k],y.new_angular[k]})for(int d=0;d<3;++d)check(v[d]);
        CHECK(q==buf+79);
    }
    CHECK(std::fgetc(f)==EOF && !std::ferror(f));std::fclose(f);
    CHECK(api.release(session)==D6_OK && api.close(module)==D6_OK);
    std::cout<<"FP6 XYZ host="<<ext.scalar_bytes<<" rows=2240 checks="<<checks
             <<" negative_zero="<<negative<<" differences="<<differences<<"\n";
    CHECK(!differences && negative && checks==53760);
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
