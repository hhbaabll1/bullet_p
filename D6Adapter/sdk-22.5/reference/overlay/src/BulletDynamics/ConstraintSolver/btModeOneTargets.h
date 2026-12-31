#ifndef BT_MODE_ONE_TARGETS_H
#define BT_MODE_ONE_TARGETS_H
#include "LinearMath/btScalar.h"
#include "btSolverConstraint.h"
#include <stdexcept>
// Only the temporary SI pool uses this scratch field. No getInfo2 replay,
// no changes to declared motor settings or to the Bullet row layout.
namespace btModeOne {
struct Capture {
    btScalar* base;
    btSolverConstraint* row;
    int stride, count;
};
extern thread_local Capture* current;
struct Guard {
    Capture* prior;
    explicit Guard(Capture* x):prior(current){current=x;}
    ~Guard(){current=prior;}
};
inline btScalar& target(Capture& c,int offset){
    if(offset<0 || offset%c.stride || offset/c.stride>=c.count)
        throw std::runtime_error("invalid native target offset");
    return c.row[offset/c.stride].m_rhsPenetration;
}
inline void store(btScalar* base,int offset,btScalar x){
    if(current && current->base==base)target(*current,offset)=x;
}
inline void scale(btScalar* base,int offset,btScalar s){
    if(current && current->base==base)target(*current,offset)*=s;
}
inline void bounce(btScalar* base,int offset,btScalar x,bool lower){
    if(current && current->base==base){
        btScalar& t=target(*current,offset);
        if(lower ? x>t : x<t)t=x;
    }
}
}
#endif
