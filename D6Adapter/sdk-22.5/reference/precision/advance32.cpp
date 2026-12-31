// One translation unit with private FP32 types and only scalar arrays at
// the bridge. Never link the two Bullet vector ABIs into the same namespace.
#ifdef BT_USE_DOUBLE_PRECISION
#undef BT_USE_DOUBLE_PRECISION
#endif
#include <cmath>
#include <cfloat>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <cassert>
#include <new>
#include <algorithm>
#include <limits>
namespace {
#include "/home/ai/wangky/physics/D6/bullet/bullet3-master/src/LinearMath/btTransformUtil.h"
static_assert(sizeof(btScalar)==4,"D6 source motion must be binary32");
struct Local {
    btVector3 m_invInertiaLocal,omega;
    btTransform m_worldTransform;
    const btVector3& getAngularVelocity()const{return omega;}
    const btTransform& getWorldTransform()const{return m_worldTransform;}
    btVector3 getLocalInertia()const;
    btVector3 computeGyroscopicForceExplicit(float)const;
    btVector3 computeGyroscopicImpulseImplicit_Body(float)const;
    btVector3 computeGyroscopicImpulseImplicit_World(float)const;
};
#include "gyro32.inc"
float f(double x){
    return std::abs(x)<=FLT_MAX?float(x):std::numeric_limits<float>::quiet_NaN();
}
btVector3 vec(const double* p){return btVector3(f(p[0]),f(p[1]),f(p[2]));}
btMatrix3x3 basis(const double* x){
    return btMatrix3x3(f(x[0]),f(x[1]),f(x[2]),f(x[3]),f(x[4]),f(x[5]),f(x[6]),f(x[7]),f(x[8]));
}
bool valid(const double* a,int count){
    for(int k=0;k<count;k++)if(!std::isfinite(a[k])||std::abs(a[k])>FLT_MAX)return false;
    return true;
}
}
extern "C" bool d6vAdvance32(const double* state,const double* velocity,double dt,double* result){
    if(!valid(state,12)||!valid(velocity,6)||!(f(dt)>0))return false;
    btTransform initial(basis(state+3),vec(state)),next;
    const btVector3 spin=vec(velocity+3);
    if(!std::isfinite(spin.length2()))return false;
    btTransformUtil::integrateTransform(initial,vec(velocity),spin,f(dt),next);
    for(int i=0;i<3;i++){
        result[i]=next.getOrigin()[i];
        for(int j=0;j<3;j++)result[3+3*i+j]=next.getBasis()[i][j];
    }
    return valid(result,12);
}
extern "C" bool d6vLoad32(const double* a,unsigned gyro,double dt,double maxForce,double* delta){
    if(!valid(a,22)||!(f(dt)>0))return false;
    const float h=f(dt);
    Local b;
    b.m_worldTransform=btTransform(basis(a),btVector3(0,0,0));
    b.m_invInertiaLocal=vec(a+9);b.omega=vec(a+12);
    const auto& r=b.m_worldTransform.getBasis();
    const auto inv=r.scaled(b.m_invInertiaLocal)*r.transpose();
    const auto dv=vec(a+15)*f(a[21])*h;
    auto dw=vec(a+18)*inv*h;
    if(gyro&1u)dw-=b.computeGyroscopicForceExplicit(f(maxForce))*inv*h;
    if(gyro&2u)dw+=b.computeGyroscopicImpulseImplicit_World(h);
    if(gyro&4u)dw+=b.computeGyroscopicImpulseImplicit_Body(h);
    for(int i=0;i<3;i++){delta[i]=dv[i];delta[i+3]=dw[i];}
    return valid(delta,6);
}
