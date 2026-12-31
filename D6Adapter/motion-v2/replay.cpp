// Replay the exact original inputs behind the historical Step 19 row outliers.
// No historical expected state is supplied to the aligned engine.
#define main original_stored55
#include "PGSStoredImpulseOracleTest.cpp"
#undef main
#define D6Drive D6ApiDrive55
#define D6Limit D6ApiLimit55
#include "motion.h"
#undef D6Limit
#undef D6Drive
#include <fstream>
#include <sstream>
#include <map>
#include <tuple>
#include <array>
namespace {
D6YApi api{};
void check55(bool ok,const char* text){if(!ok)throw std::runtime_error(text);}
D6Vec3 d6(PxVec3 v){return {v.x,v.y,v.z};}
#include "fixture.inc"
struct Field{
    int joint,prepared,packed,end;
    double actual,expected,bound;
};
using Key=std::tuple<bool,int,int>;
std::map<Key,std::vector<Field>> matrix;
void read(const char* file){
    std::ifstream in(file);std::string line;
    check55(bool(std::getline(in,line)),"input");
    while(std::getline(in,line)){
        std::istringstream row(line);std::string t[14];for(auto& s:t)check55(bool(std::getline(row,s,',')),"csv");
        check55((t[0]=="native"||t[0]=="stored")&&(t[7]=="linear0"||t[7]=="linear1")&&t[8]=="0","scope");
        matrix[{t[0]=="stored",std::stoi(t[1]),std::stoi(t[2])}].push_back({
            std::stoi(t[3]),std::stoi(t[4]),std::stoi(t[5]),t[7]=="linear1",
            std::stod(t[9]),std::stod(t[10]),std::stod(t[13])});
    }
}
void replay(bool stored){
    storedOracleUseDelta=stored;
    int id=0,hit=0,reproduced=0,over=0,exact=0;
    for(int n:{1,2})for(int tiny:{0,1})for(int cap:{0,1})for(int forces:{0,1})
    for(int accel:{0,1})for(int pre:{0,1})for(float dt:{1.f/60,1.f/120}){
        caseId=id++;int last=-1;
        for(auto& f:matrix)if(std::get<0>(f.first)==stored&&std::get<1>(f.first)==caseId)
            last=std::max(last,std::get<2>(f.first));
        if(last<0)continue;
        auto c=config(n,tiny,cap,forces,accel,pre,false);World w(c);
        for(frameId=0;frameId<=last;++frameId){
            const float sign=(frameId/60)%2?-1.f:1.f;
            for(int j=0;j<n;++j)c.p[j].axes[j?1:0].targetPosition=sign*.1f;
            w.set(c);
            auto it=matrix.find({stored,caseId,frameId});
            if(it==matrix.end()){w.step(dt,sign);continue;}
            D6YBody b[3]{};D6YJoint j[2]{};D6YState y[3]{};D6YTrace trace[2]{};
            for(int i=0;i<=n;++i){
                auto& rb=*w.bodies[i];auto pose=toPhysX(rb.getCenterOfMassTransform()).getNormalized();
                b[i].pose={d6(pose.p),{pose.q.x,pose.q.y,pose.q.z,pose.q.w}};
                if(!i)continue;
                b[i].linear=d6(px(rb.getLinearVelocity()));b[i].angular=d6(px(rb.getAngularVelocity()));
                b[i].force=d6(force(i)*sign);b[i].torque=d6(torque(i)*sign);
                b[i].inverse_mass=rb.getInvMass();b[i].inverse_inertia=d6(px(rb.getInvInertiaDiagLocal()));
                j[i-1]=make55(i-1,c.p[i-1]);
            }
            D6YStep s{D6Y_VERSION,sizeof s,unsigned(n+1),unsigned(n),dt,100,100,D6Y_RESTART,b,j,1};
            check55(api.step(&s,sizeof s,y,3,trace,2)==D6_OK,"replay");
            w.step(dt,sign);
            for(const auto& f:it->second){
                const auto& old=w.joints.at(f.joint)->getPreparedRows();
                check55(f.prepared>=0&&f.prepared<old.count&&unsigned(f.packed)<trace[f.joint].count,"row");
                const auto& prod=old.rows[f.prepared];const auto& now=trace[f.joint].rows[f.packed];
                double x=f.end?prod.linear1.x:prod.linear0.x,z=f.end?now.linear1.x:now.linear0.x;
                check55(f.bound==2e-5*std::abs(f.expected)+1e-32&&std::abs(f.actual-f.expected)>f.bound,"threshold");
                reproduced+=int(x==f.actual);over+=int(std::abs(z-f.expected)>f.bound);exact+=int(z==f.expected);++hit;
                std::printf("replay,%d,%d,%d,%d,%d,%d,%.17g,%.17g,%.17g,%.17g\n",stored,caseId,frameId,f.joint,f.packed,f.end,x,z,f.expected,f.bound);
            }
        }
    }
    std::printf("HISTORICAL stored=%d fields=%d original_reproduced=%d aligned_exact=%d over=%d\n",stored,hit,reproduced,exact,over);
    check55(hit==(stored?56:64)&&reproduced==hit&&!over&&exact==hit,"historical admission");
}
}
int main(int argc,char** argv)try{
    check55(argc==2&&!d6y_query(D6Y_VERSION,sizeof api,&api),"arguments");
    read(argv[1]);replay(false);replay(true);check55(!failures,"original checks");
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return 1;}
