#pragma once
#include <cstdio>
namespace finalcase {
enum Extra { LockAll=6, Distance, TwistRange, Cone, Pyramid, SwingDrive, SlerpDrive, SplitSwing };
inline bool swingPose(int kind) { return kind>=Cone; }
template<class V> inline void vec(const V& v) {
    std::printf(",%.9g,%.9g,%.9g",v.x,v.y,v.z);
}
template<class V> inline void header(int m,int p,unsigned n,float l0,float a0,float l1,float a1,
                                    const V& ca,const V& cb,const V& off) {
    std::printf("%d,%d,-1,%u,%.9g,%.9g,%.9g,%.9g",m,p,n,l0,a0,l1,a1);
    vec(ca);vec(cb);vec(off);std::putchar('\n');
}
template<class V> inline void row(int m,int p,unsigned k,const V& l0,const V& a0,const V& l1,const V& a1,
                               float err,float vel,float lo,float hi,unsigned flags,unsigned hint,float s,float d) {
    std::printf("%d,%d,%u,%u,%u",m,p,k,flags,hint);
    vec(l0);vec(a0);vec(l1);vec(a1);
    std::printf(",%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",err,vel,lo,hi,s,d);
}
}
