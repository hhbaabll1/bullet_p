#include <d6l/host.hpp>
#include "../../v1/src/state.hpp"
#include "../../v1/src/graph.hpp"
#include <algorithm>
namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
struct LifecycleAccess {
    using State=Joint::State;
    static State& state(Joint& j){return *j.state_;}
    static void clock(World& w,btScalar& carry,btScalar& fixed,bool restore){
        if(restore){w.m_localTime=carry;w.m_fixedTimeStep=fixed;}
        else{carry=w.m_localTime;fixed=w.m_fixedTimeStep;}
    }
};
}
}
