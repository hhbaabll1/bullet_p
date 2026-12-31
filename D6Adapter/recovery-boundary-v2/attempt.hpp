#pragma once
#include <functional>
#include <memory>
#include <vector>
class btPhysXTgsDynamicsWorld;
class btPhysXContactRouting;
namespace d6lr {
struct Attempt {
    const btPhysXTgsDynamicsWorld* world;
    const btPhysXContactRouting* route;
    std::function<void()> actors,scene;
    unsigned count=0;
    bool entered=false;
    Attempt(const btPhysXTgsDynamicsWorld* w,const btPhysXContactRouting* r):world(w),route(r){}
};
extern thread_local Attempt* current;
}
