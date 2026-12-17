#pragma once
#include "three_state.hpp"

namespace three {
inline void printVel(const Vel& s) {
    for (auto a:{s.v,s.w}) for (int k=0;k<3;k++) std::printf(" %.12g",a[k]);
}

// Each SI sweep is bounded by its actual pool values. The change from
// its exit to the next entry is the intervening TGS solve. At the final
// boundary use post-tick writeback, including any remaining TGS sweeps.
inline void balance(const Config& cfg,const Sample& s,bool angular) {
    const auto axis=[&](const Vel& x){ return angular?x.w:x.v; };
    const auto *u=axis(s.start.speed),*v=axis(s.end.speed),*f=axis(s.force),*load=axis(s.load);
    const double tol=1e-5;
    double total=0;
    for (int k=0;k<3;++k) {
        const double response=k?f[k]:f[0]-f[1]-f[2];
        NEAR(v[k]-u[k],dt*(response+load[k]),tol);
        total+=v[k]-u[k]-dt*load[k];
    }
    NEAR(total,f[0]*dt,2e-5);
    if (!angular || cfg.twist) {
        const bool servo=trial==Servo || trial==ServoLoad;
        const int sign=trial==Negative || ((trial==Batch || trial==Single) && step>32)?-1:1;
        if (!servo) NEAR(f[0],sign*(angular?4:16),.001);
        VERIFY(f[0]*sign>0);
        if (trial<=Negative) VERIFY(f[1]*sign>.1 && f[2]*sign>.1);
    } else {
        for (int k=0;k<3;++k) NEAR(f[k],0,tol);
    }
#ifdef D6_OBSERVE_THREE
    VERIFY(int(s.rounds.size())==siBudget());
    const auto* input=axis(s.rounds.front().before);
    double si[3]={},tg[3]={},displacement[3]={};
    bool returnToSi=false,toTgs=false;
    for (int k=0;k<3;++k) NEAR(input[k],u[k]+load[k]*dt,tol);
    for (unsigned i=0;i<s.rounds.size();++i) {
        const auto& r=s.rounds[i];
        const auto *a=axis(r.before),*b=axis(r.after);
        const auto* c=i+1<s.rounds.size()?axis(s.rounds[i+1].before):v;
        VERIFY(r.iteration==int(i) && r.nativeRows==(cfg.twist?6:3));
        VERIFY(r.driveRows==(s.tgs?0:1+int(cfg.twist)));
        for (int k=0;k<3;++k) {
            si[k]+=b[k]-a[k];
            tg[k]+=c[k]-b[k];
            if (i<8) displacement[k]+=c[k]*dt/8;
        }
        // Neither solver is allowed to change the other's private follower.
        NEAR(a[2],b[2],tol);
        NEAR(b[1],c[1],tol);
        if (i+1<s.rounds.size()) {
            toTgs|=std::abs(b[0]-a[0])>1e-6;
            returnToSi|=std::abs(c[0]-b[0])>1e-6;
        }
    }
    if (trial==Loaded && (!angular || cfg.twist)) VERIFY(toTgs && returnToSi);
    NEAR(si[1],dt*f[1],tol);
    NEAR(tg[2],dt*f[2],tol);
    NEAR(si[0],dt*((s.tgs?0:f[0])-f[1]),tol);
    NEAR(tg[0],dt*((s.tgs?f[0]:0)-f[2]),tol);
    for (int k=0;k<3;++k) {
        const double q=angular?s.end.angle[k]-s.start.angle[k]:s.end.x[k]-s.start.x[k];
        NEAR(q,displacement[k],3e-6);
    }
#endif
}

inline void inspect(const Config& cfg,const Sample& s,const Vel& expected) {
    const int drives=cfg.twist?2:1;
    VERIFY(s.si==(cfg.twist?6:3)+(s.tgs?0:drives) && s.tg==6+(s.tgs?drives:0));
    VERIFY(s.overlap==(trial==LongTGS?9:10));
    for (int k=0;k<3;++k) {
        NEAR(s.load.v[k],expected.v[k],1e-6);
        NEAR(s.load.w[k],expected.w[k],1e-6);
        NEAR(s.end.x[k],s.end.x[0],.003);
        NEAR(s.end.angle[k],s.end.angle[0],.003);
    }
    if (trace) {
        std::printf("sample %d %s %d %d %d %d %d",context,labels[trial],step,s.tgs,s.si,s.tg,s.overlap);
        printVel(s.load); printVel(s.force); printVel(s.start.speed); printVel(s.end.speed);
        for (auto a:{s.start.x,s.start.angle,s.end.x,s.end.angle}) for (int k=0;k<3;++k) std::printf(" %.12g",a[k]);
        std::puts("");
        for (const auto& r:s.rounds) {
            std::printf("sweep %d %s %d %d %d %d",context,labels[trial],step,r.iteration,r.driveRows,r.nativeRows);
            printVel(r.before); printVel(r.after); std::puts("");
        }
    }
    balance(cfg,s,false); balance(cfg,s,true);
}
}
