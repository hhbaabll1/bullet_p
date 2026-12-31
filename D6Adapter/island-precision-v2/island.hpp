#pragma once
// Component arithmetic of the original Bullet scalar prepare, independent of
// the word size of the host. No Bullet types cross this private header's ABI.
#include <cmath>
#include <limits>
#include <stdexcept>
namespace island32 {
inline float narrow(double v){
    if(!std::isfinite(v) || std::abs(v)>std::numeric_limits<float>::max())
        throw std::domain_error("island component out of FP32 range");
    return float(v);
}
struct Vec {
    float x,y,z;
    Vec(float a,float b,float c):x(a),y(b),z(c){}
    explicit Vec(const btVector3& v):Vec(narrow(v[0]),narrow(v[1]),narrow(v[2])){}
    float dot(const Vec& b)const{return (x*b.x+y*b.y)+z*b.z;}
    Vec operator*(float f)const{return Vec(x*f,y*f,z*f);}
    Vec mul(const Vec& v)const{return Vec(x*v.x,y*v.y,z*v.z);}
    btVector3 value()const{return btVector3(x,y,z);}
};
struct Tensor {
    Vec axis[3],inv;
    explicit Tensor(const btRigidBody& b):axis{Vec(b.getCenterOfMassTransform().getBasis()[0]),
      Vec(b.getCenterOfMassTransform().getBasis()[1]),Vec(b.getCenterOfMassTransform().getBasis()[2])},
      inv(b.getInvInertiaDiagLocal()){}
    Vec row(int k,const Vec& d)const{
        const Vec q=axis[k].mul(d);
        return Vec(axis[0].dot(q),axis[1].dot(q),axis[2].dot(q));
    }
    template<class Columns> void columns(Columns& c,const Vec& d)const{
        // R diag(d) R^T is symmetric only in exact arithmetic. Scale the
        // output row first, then transpose for the provider's column layout.
        const Vec a=row(0,d),b=row(1,d),v=row(2,d);
        c[0]={a.x,b.x,v.x};
        c[1]={a.y,b.y,v.y};
        c[2]={a.z,b.z,v.z};
    }
};
inline void metric(const btRigidBody& b,D6MetricV1& m,int i){
    const Tensor t(b);
    const auto& d=t.inv;
    t.columns(m.root[i],Vec(std::sqrt(d.x),std::sqrt(d.y),std::sqrt(d.z)));
    t.columns(m.inertia[i],d);
}
template<class Columns>
inline Vec apply(const Columns& c,const Vec& v){
    return Vec(Vec(c[0].x,c[1].x,c[2].x).dot(v),
               Vec(c[0].y,c[1].y,c[2].y).dot(v),
               Vec(c[0].z,c[1].z,c[2].z).dot(v));
}
template<class Scale>
inline float prepare(const btRigidBody& a,const btRigidBody& b,btSolverConstraint& r,
                     const Scale& s,bool scaled,const D6MetricV1& m,float& base){
    const Vec la(r.m_contactNormal1),lb(r.m_contactNormal2);
    const Vec aa(r.m_relpos1CrossNormal),ab(r.m_relpos2CrossNormal);
    const auto ia=apply(m.inertia[0],aa),ib=apply(m.inertia[1],ab);
    const auto ca=ia.mul(Vec(a.getAngularFactor()))*s.angular0;
    const auto cb=ib.mul(Vec(b.getAngularFactor()))*s.angular1;
    r.m_angularComponentA=ca.value();
    r.m_angularComponentB=cb.value();
    const float ma=narrow(a.getInvMass()),mb=narrow(b.getInvMass());
    base=((la*ma).dot(la)+ia.dot(aa))+(lb*mb).dot(lb)+ib.dot(ab);
    if(scaled)
        return la.dot(la)*ma*s.linear0+lb.dot(lb)*mb*s.linear1+aa.dot(ca)+ab.dot(cb);
    return base;
}
}
