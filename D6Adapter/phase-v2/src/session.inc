// Per-call lifetime. No adapter descriptors, stored world pointer or joint
// handles are added to a Bullet object. Compiled only into this host copy.
#include <unordered_map>
#include <unordered_set>
#include <functional>
#include <vector>
class btRigidBody;
class btTypedConstraint;
class btConstraintSolver;
struct btPrepared1D;
namespace btTwo {
struct Motion {
    btVector3 linear,angular,finalLinear,finalAngular;
    bool integrated=false;
};
struct Pair {
    btScalar position=0,velocity=0,velocitySeed=0;
    bool positionApplied=false,velocityApplied=false,hasVelocity=false;
};
struct Session {
    btPhysXTgsDynamicsWorld* world=nullptr;
    btConstraintSolver* solver=nullptr;
    int positions=0,velocities=0;
    unsigned flags=0;
    bool restart=false,warm=false,allowScaled=false,kinematic=false;
    std::unordered_set<const btTypedConstraint*> owners;
    std::unordered_map<const btPrepared1D*,Pair> history;
    std::unordered_map<btRigidBody*,Motion> motion;
    std::function<bool()> preflight;
    std::vector<std::function<void(bool)>> stage;
};
extern thread_local Session* current;
unsigned version();
inline Session* get(const btPhysXTgsDynamicsWorld* w) {
    return current && current->world==w ? current : nullptr;
}
}
