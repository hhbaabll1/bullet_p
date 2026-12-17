#pragma once
#include <cstdio>
#include <cmath>
#include <stdexcept>

namespace finalcase {
constexpr float dt=1.f/128.f;
constexpr int steps=32;
enum Mode { Free, LockX, LockTwist, DriveX, DriveTwist, LimitX };
struct Case { const char* name; Mode mode; float massA,massB,vxA,vxB,wxA,wxB; };
// Binary-exact targets. Limits are reached on step 8 (no impact interpolation).
const Case cases[]={
    {"free",Free,0,1,0,1,0,-1},
    {"lock_x",LockX,0,1,0,2,0,0},
    {"lock_x_pair",LockX,2,1,-1,2,0,0},
    {"lock_twist",LockTwist,0,1,0,0,0,2},
    {"lock_twist_pair",LockTwist,1,2,0,0,-1,2},
    {"drive_x",DriveX,0,1,0,0,0,0},
    {"drive_x_pair",DriveX,2,1,0,0,0,0},
    {"drive_twist",DriveTwist,0,1,0,0,0,0},
    {"drive_twist_pair",DriveTwist,1,2,0,0,0,0},
    {"upper",LimitX,0,1,0,1,0,0},
    {"lower",LimitX,0,1,0,-1,0,0},
    {"limit_pair",LimitX,2,1,0,1,0,0}
};
inline void emit(const char* engine,const Case& c,int frame,int body,
                 double x,double qx,double qw,double vx,double wx) {
    if (!std::isfinite(x+qx+qw+vx+wx) || std::abs(qx*qx+qw*qw-1)>1e-5)
        throw std::runtime_error("invalid trajectory");
    std::printf("%s,%s,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                engine,c.name,frame,body,x,qx,qw,vx,wx);
}
}
