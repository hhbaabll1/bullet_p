// Frozen first-party scalar traces, Step 1-3. Reconstruct each call with its
// actual incoming deltas. This checks the row update independently of how the
// preceding sweep, cache, preparation or integration produced those deltas.
#include <d6j/host.h>
#include <d6r/host.h>
#include <d6x/host.hpp>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using Fields=std::vector<std::string>;
void require(bool ok,const std::string& message){
    if(!ok)throw std::runtime_error(message);
}
#define OK(expr) do{auto rc_=(expr);require(rc_==D6_OK,std::string(#expr)+" rc="+std::to_string(rc_));}while(0)
Fields read(std::istream& in,size_t columns){
    std::string line,cell;
    require(bool(std::getline(in,line)),"unexpected EOF");
    while(!line.empty() && line.back()=='\r')line.pop_back();
    std::istringstream row(line);
    Fields result;
    while(std::getline(row,cell,','))result.emplace_back(cell);
    require(result.size()==columns && !line.empty() && line.back()!=',',"invalid column count");
    return result;
}
double number(const std::string& s){
    size_t n=0;
    const double value=std::stod(s,&n);
    require(s.size()==n && std::isfinite(value) && double(float(value))==value,"bad FP32 input "+s);
    return value;
}
void negative(const D6JHostV2& api,const D6JInputV2& x,unsigned& rejections){
    auto reject=[&](D6JInputV2 v,uint32_t in=sizeof(D6JInputV2),uint32_t out=sizeof(D6JResultV2)){
        D6JResultV2 sentinel{};
        std::memset(&sentinel,0x5a,sizeof sentinel);
        std::array<unsigned char,sizeof sentinel> before{};
        std::memcpy(before.data(),&sentinel,before.size());
        const auto code=api.evaluate(&v,in,&sentinel,out);
        require(code!=D6_OK && code!=D6_INTERNAL && !std::memcmp(before.data(),&sentinel,before.size()),
                "invalid row accepted or output overwritten index="+std::to_string(rejections));
        ++rejections;
    };
    auto bad=x;bad.version=0;reject(bad);
    bad=x;bad.reserved=1;reject(bad);
    bad=x;bad.rhs=std::numeric_limits<double>::quiet_NaN();reject(bad);
    bad=x;bad.delta_angular[1][2]=std::numeric_limits<double>::infinity();reject(bad);
    bad=x;bad.inverse_diagonal=0;reject(bad);
    bad=x;bad.lower=1;bad.upper=-1;reject(bad);
    bad=x;bad.mode=0;reject(bad);
    bad=x;bad.rhs=std::numeric_limits<double>::max();reject(bad);
    reject(x,sizeof x-1);
    reject(x,sizeof x,sizeof(D6JResultV2)-1);
}

void replay(const D6JHostV2& api,const char* steps,const char* poses,const char* path){
    std::ifstream op(steps),input(poses);
    require(op.good() && input.good(),"missing frozen reference");
    const Fields expected={"case","frame","seq","sweep","row","kernel","ja","jb","aa","ab",
        "invA","invB","invDiag","rhs","cfm","lower","upper","dva","dvb","dwa","dwb","previous",
        "begin","dotA","dotB","mulA","subA","mulB","raw","candidate","stored","applied",
        "storedDelta","newA","newB","newWA","newWB"};
    const Fields bodies={"case","frame","xa","va","qxa","qwa","wa","invMa","invIa",
                          "xb","vb","qxb","qwb","wb","invMb","invIb"};
    require(read(op,expected.size())==expected && read(input,bodies.size())==bodies,
            "trace/input header mismatch");
    std::ofstream out(path);
    require(out.good(),"cannot create replay report");
    out<<"case,frame,seq,sweep,row";
    for(size_t i=22;i<expected.size();++i)out<<','<<expected[i];
    out<<",residual,zero_sign_differences\n"<<std::setprecision(17);

    const char* cases[]={"free","lock_x","lock_x_pair","lock_twist","lock_twist_pair",
        "drive_x","drive_x_pair","drive_twist","drive_twist_pair","upper","lower","limit_pair"};
    unsigned calls=0,matching=0,zeroSigns=0,rejections=0;
    for(unsigned c=0;c<12;++c)for(int f=1;f<=32;++f){
        const auto b=read(input,bodies.size());
        const auto frame=std::to_string(f);
        require(b[0]==cases[c] && b[1]==frame,"body alignment "+b[0]+" frame "+b[1]);
        const int count=c==0?0:(c>=9?2:1);
        for(int seq=0;seq<count*5;++seq){
            const auto row=read(op,expected.size());
            const std::string id=b[0]+"/"+frame+"/"+std::to_string(seq);
            require(row[0]==b[0] && row[1]==frame && row[2]==std::to_string(seq)
                && row[3]==std::to_string(1+seq/count) && row[4]==std::to_string(seq%count)
                && row[5]=="scalar_reference","misaligned operation "+id);
            D6JInputV2 x{};
            x.version=D6X_ABI_V2;x.size=sizeof x;x.policy=D6J_SOURCE32;
            x.mode=D6R_NATIVE;x.movable=3;
            x.previous=number(row[21]);x.rhs=number(row[13]);x.cfm=number(row[14]);
            x.inverse_diagonal=number(row[12]);x.lower=number(row[15]);x.upper=number(row[16]);
            for(unsigned k=0;k<2;++k){
                const auto mass=number(row[10+k]);
                require(mass==number(b[k?14:7]),"mass mismatch "+id);
                x.scale[k]=1;
                x.linear[k][0]=number(row[6+k]);
                x.angular[k][0]=number(row[8+k]);
                // These fixtures have principal rotation about X and unit
                // inertia for dynamic bodies. Static world inertia is zero.
                x.angular_component[k][0]=x.angular[k][0]*number(b[k?15:8]);
                x.delta_linear[k][0]=number(row[17+k]);
                x.delta_angular[k][0]=number(row[19+k]);
                for(unsigned j=0;j<3;++j){
                    x.inv_mass[k][j]=mass;
                    x.linear_factor[k][j]=x.angular_factor[k][j]=1;
                }
            }
            D6JResultV2 y{};
            const auto code=api.evaluate(&x,sizeof x,&y,sizeof y);
            require(code==D6_OK,"evaluate "+id+" status="+std::to_string(code));
            const double values[]={y.begin,y.dot[0],y.dot[1],y.mul[0],y.sub_a,y.mul[1],
                y.raw,y.candidate,y.stored,y.applied,y.stored_delta,y.new_linear[0][0],
                y.new_linear[1][0],y.new_angular[0][0],y.new_angular[1][0]};
            out<<row[0]<<','<<frame<<','<<seq<<','<<row[3]<<','<<row[4];
            unsigned signDifferences=0;
            for(unsigned i=0;i<15;++i){
                const double ref=number(row[22+i]);
                if(values[i]!=ref){
                    std::cerr<<std::setprecision(17)<<id<<' '<<expected[22+i]<<" actual="<<values[i]<<" source="<<ref<<'\n';
                    throw std::runtime_error("unequal FP32 field");
                }
                // Only X was logged. The signs of the missing Y/Z zeros
                // cannot be recovered. Count all zero-sign differences.
                if(ref==0 && std::signbit(values[i])!=std::signbit(ref))++signDifferences;
                out<<','<<values[i];++matching;
            }
            for(unsigned k=0;k<2;++k)for(unsigned j=1;j<3;++j)
                require(y.new_linear[k][j]==0 && y.new_angular[k][j]==0,"transverse velocity "+id);
            // Residual is not present in the historic file. Check the linked
            // scalar expression separately, outside the 15 frozen fields.
            const auto residual=double(float(number(row[31])*(1.0/x.inverse_diagonal)));
            require(y.residual==residual,"residual "+id);
            zeroSigns+=signDifferences;
            out<<','<<y.residual<<','<<signDifferences<<'\n';
            if(calls==0)negative(api,x,rejections);
            ++calls;
        }
    }
    require(input.peek()==EOF && op.peek()==EOF && !input.bad() && !op.bad(),"extra frozen data");
    out.close();
    require(out.good() && calls==2240 && matching==33600 && rejections==10,"incomplete replay");
    std::cout<<"FP6 REPLAY PASS rows="<<calls<<" fields="<<matching<<" derived_residuals="<<calls
             <<" zero_sign_differences="<<zeroSigns<<" rejected="<<rejections<<'\n';
}
}
int main(int argc,char** argv){
    if(argc!=5)return 2;
    D6XApiV2 api{};D6XHandle module=0,session=0;
    int result=0;
    try{
        OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
        OK(api.open(argv[1],std::strlen(argv[1]),&module));
        OK(api.acquire(module,D6X_ADVANCED,&session));
        D6JHostV2 j{};
        OK(api.extension(session,D6J_EXT_HOST,D6X_ABI_V2,sizeof j,&j));
        replay(j,argv[2],argv[3],argv[4]);
    }catch(const std::exception& e){
        std::cerr<<"FP6 REPLAY FAIL "<<e.what()<<'\n';result=1;
    }
    if(session && api.release(session)!=D6_OK)return 3;
    if(module && api.close(module)!=D6_OK)return 4;
    return result;
}
