"""Build a pure logic harness from version-pinned D6 sources, without OpenGL or SDK dependencies.
Controlled event, telemetry and row fixtures only. No live window, imported weights or dynamics.
"""
import hashlib,sys
from pathlib import Path
base=Path(sys.argv[1])
out=Path(sys.argv[2])
def original(name,sha):
    source=(base/name).read_text('utf-8')
    if hashlib.sha256(source.encode()).hexdigest()!=sha:raise ValueError(name+' source differs')
    lines=source.splitlines(keepends=True)
    def fragment(a,b):
        return f'\n#line {a} "{name}"\n'+''.join(lines[a-1:b])+'\n#line 1 "fixture.cpp"\n'
    return fragment
c=original('WalkingCandidate.cpp','e8c0a4db5b3bbc413840a0ff79e54ca3efb204803934039de2a839b66756b5f5')
v=original('WalkingInteractiveViewer.h','9f769b96aaa910e06ac58b29bea85a78798d3d8e93b05393f134febead1c6669')
r=original('WalkingContactRig.h','c651c7073b8f7dcd548715c315ef939740ac82073a4184018f378400bd5e2e8c')
m=original('WalkingMixedSolver.h','70b01ac91809af85c6b6f9b7f42c756e6df7c6a3ff976f0b1d7700a394c6c5f8')
source=r'''
#include <array>
#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <iostream>
#include <iomanip>
#include <limits>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <vector>
#define MICRODUCK_WALKING_VIEWER 1
void need(bool ok,std::string msg){if(!ok)throw std::runtime_error(msg);}
void verify(bool ok,std::string msg){need(ok,msg);}
#define CHECK(x) need(bool(x),#x)
template<class F> void reject(F f){try{f();}catch(std::exception const&){return;}throw std::runtime_error("rejection expected");}
using WalkingTwist=std::array<double,3>;
using WPARAM=uintptr_t;
using LPARAM=intptr_t;
enum {VK_NUMPAD0=96,VK_NUMPAD9=105,VK_BACK=8,VK_CLEAR=12,VK_RETURN=13,VK_ESCAPE=27,VK_SPACE=32,
      VK_PRIOR=33,VK_NEXT=34,VK_END=35,VK_HOME=36,VK_LEFT=37,VK_UP=38,VK_RIGHT=39,VK_DOWN=40,
      VK_INSERT=45,VK_F8=119,VK_F9=120,WM_CLOSE=16};
struct Snapshot{unsigned episode=0,steps=0;bool guard=false,complete=false;};
''' + c(14,38)+c(56,142)+v(19,22)+v(41,57)+r(39,43)+r'''
struct Keys{
    Session session_;
    std::ostringstream events_;
    int window_=0;
    int closed=0;
    void PostMessageW(int,int msg,int,int){CHECK(msg==WM_CLOSE);++closed;}
''' + v(66,144) + r'''
};
struct Fixture{
    struct Timing{unsigned substeps=0;};
    struct Scene {
        Timing current;
        Timing timing()const{return current;}
        D6ResidualWarnings warnings;
        D6ResidualWarnings& residualWarnings(){return warnings;}
        void injectPreContactState(std::string){}
    } data,*scene_=&data;
    unsigned recoveryWarningSteps_=0,recoveryStartStep_=0;
    std::string recoveryMode_="WALK", recoveryPose_="home", recoveryDirectory_=".";
    bool recoveryOverdue_=false, oldGuard_=false;
    std::vector<std::string> log;
    void recordRecovery(const std::string& key,std::string txt){log.push_back(key+":"+txt);}
''' + c(259,260)+c(274,300)+c(733,736)+r'''
    void tick(const std::string& mode,unsigned step){
        scene_->current.substeps=step;
        const std::vector<std::string> row{"target",mode};
''' + c(795,802)+r'''
    }
    void sum(unsigned next,D6ResidualWarnings& residualWarnings_,double a,double b){
        struct Phase{bool mixedWarnedWriteback;double mixedResidual;};
        Phase phases_[]={{a>0,a},{b>0,b}};
''' + r(630,641)+r'''
        scene_->current.substeps=next;
        const auto timing=scene_->timing();
''' + c(457,464)+r'''
    }
};
using btScalar=float;
using Vector=std::vector<double>;
using CertifiedVelocities=std::vector<double>;
template<class T> using btAlignedObjectArray=std::vector<T>;
struct btSolverBody{
    using V=std::array<float,3>;
    V m_linearVelocity{},m_angularVelocity{},m_externalForceImpulse{},m_externalTorqueImpulse{},dl{},da{};
    V getDeltaLinearVelocity()const{return dl;}
    V getDeltaAngularVelocity()const{return da;}
};
struct Bounds{btScalar m_lowerLimit,m_upperLimit;int m_frictionIndex;};
struct LiveRow{Bounds* slot;};
struct ContactEquations{double friction;};
''' + m(627,661)+r'''
int main()try{
    // Viewer-only option parser, including forbidden combinations.
    std::vector<std::string> arg{"test","--backend","d6","--model-dir",".","--params",".","--initial",".",
       "--foot-data",".","--armature",".","--output",".","--view-assets",".","--active-recovery-dir",".",
       "--active-recovery-pose","home","--manual-push-controls","1","--recovery-timeout-warning-steps","1600",
       "--d6-residual-policy","warn"};
    auto parse=[&](){std::vector<char*> v;for(auto& s:arg)v.push_back(s.data());return options(int(v.size()),v.data());};
    auto value=[&](const std::string& name)->std::string&{
        for(size_t i=1;i+1<arg.size();i+=2)if(arg[i]==name)return arg[i+1];
        throw std::runtime_error("missing test flag: "+name);
    };
    auto& warning=value("--recovery-timeout-warning-steps");
    auto& residual=value("--d6-residual-policy");
    auto& adjustable=value("--manual-push-controls");
    CHECK(parse().at("--recovery-timeout-warning-steps")=="1600");
    for(auto invalid:{"0","1601","0.1","nan","4294967296","-4"}) {warning=invalid;reject(parse);}
    warning="1600";residual="ignore";reject(parse);residual="warn";
    adjustable="0";reject(parse);adjustable="1";CHECK(parse().size()==13);
    Fixture strict;
    reject([&](){strict.tick("TIMEOUT",0);});
    strict.tick("RECOVERY",40);strict.tick("TIMEOUT",1640);
    CHECK(strict.timedOut() && strict.log.back()=="timeout:RECOVERY->TIMEOUT");
    reject([&](){strict.tick("WALK",1644);});
    strict.prepareRecoveryPose();CHECK(!strict.timedOut());
    Fixture warn;
    warn.recoveryWarningSteps_=1600;
    warn.tick("RECOVERY",40);warn.tick("RECOVERY",1636);
    CHECK(!warn.viewerRecoveryTiming().overdue);
    warn.tick("RECOVERY",1640);
    CHECK(warn.viewerRecoveryTiming().overdue && warn.viewerRecoveryTiming().elapsedSteps==1600);
    CHECK(warn.log.back()=="timeout_warning:elapsed_steps=1600 warning_steps=1600");
    warn.tick("RECOVERY",1644);warn.tick("RECOVERY",2440);
    CHECK(warn.log.size()==2 && !warn.timedOut());
    reject([&](){warn.tick("TIMEOUT",2444);});
    warn.tick("WALK",2448);CHECK(!warn.viewerRecoveryTiming().overdue && !warn.viewerRecoveryTiming().elapsedSteps);
    warn.tick("RECOVERY",2500);warn.tick("WALK",4100);
    CHECK(warn.log.size()==5);
    warn.tick("RECOVERY",4104);warn.tick("RECOVERY",5704);CHECK(warn.log.size()==7);
    warn.prepareRecoveryPose();CHECK(!warn.viewerRecoveryTiming().overdue);
    Fixture f;
    auto& w=f.data.warnings;
    f.sum(1,w,1,1);CHECK(!w.warnedSteps);
    w.enabled=true;f.sum(2,w,.05,.07);f.sum(3,w,.02,0);
    CHECK(w.warnedSteps==2 && w.consecutiveWarnedSteps==2 && w.maxResidual==.07 && w.lastResidual==.02);
    f.sum(4,w,0,0);CHECK(!w.consecutiveWarnedSteps && w.lastWarnedStep==3);
    f.sum(5,w,.03,.08);CHECK(w.maxResidual==.08 && w.consecutiveWarnedSteps==1 && f.log.size()==3);
    Keys v;
    auto& ses=v.session_;auto& q=ses.input;
    CHECK(!v.key(VK_INSERT));q.focused=true;
    CHECK(v.controlKey(VK_INSERT,1<<16)=='0' && v.controlKey(VK_INSERT,(1<<16)|(1<<24))==VK_INSERT);
    CHECK(v.controlKey(VK_NUMPAD0+7,0)=='7' && !v.key(VK_F8));
    ses.adjustablePushes=true;CHECK(v.key(VK_INSERT)&&v.key(VK_F9)&&v.key(VK_INSERT));
    CHECK(q.pendingPushes.size()==2 && q.pendingPushes[0]==.7 && std::abs(q.pendingPushes[1]-.9)<1e-10);
    for(int i=0;i<8;i++)CHECK(v.key(VK_F8));
    CHECK(q.pushMaximum==.1);ses.passiveRecovery=true;CHECK(!v.key(VK_INSERT));ses.passiveRecovery=false;
    CHECK(v.key('8')&&q.twist[0]==.15);CHECK(v.key('1')&&!q.paused);
    CHECK(v.key('3') && q.pendingPushes.empty() && q.paused && q.reset==1 && !q.twist[0]);
    CHECK(v.key('1')&&q.paused);ses.snapshot.episode=1;ses.snapshot.complete=true;CHECK(v.key('1')&&q.paused);
    ses.snapshot.complete=false;CHECK(v.key('1')&&!q.paused);CHECK(v.key('0') && v.closed==1);
    Bounds a{-1,1,0},b{0,10,0};
    std::vector<LiveRow> native{{&a},{&b}};std::vector<ContactEquations> contacts{{.5}};
    std::vector<btScalar> impulses{1,2,.75,.25};Vector grads{0,0};
    btAlignedObjectArray<btSolverBody> body(1);
    auto accepts=[&](){return validWarningCandidate(native,contacts,1,impulses,body,{},grads);};
    CHECK(accepts());
    impulses[0]=1.01;CHECK(!accepts());impulses[0]=0;
    impulses[1]=-.1;CHECK(!accepts());impulses[1]=2;
    impulses[3]=.26;CHECK(!accepts());impulses[3]=.25;
    impulses[2]=std::numeric_limits<float>::quiet_NaN();CHECK(!accepts());impulses[2]=.75;
    grads[0]=std::numeric_limits<double>::infinity();CHECK(!accepts());grads[0]=0;
    auto high=std::numeric_limits<float>::max();
    body[0].m_linearVelocity[1]=high;body[0].dl[1]=high;body[0].m_externalForceImpulse[1]=-high;CHECK(!accepts());
    body[0]={};body[0].m_angularVelocity[2]=high;body[0].da[2]=-high;body[0].m_externalTorqueImpulse[2]=high;CHECK(!accepts());
    std::cout<<"PASS controlled viewer fragments thresholds=8 warning_events=2 residual_events=3 candidate_rejections=7 actual_windows=0\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
'''
out.write_text(source,encoding='utf-8',newline='\n')
