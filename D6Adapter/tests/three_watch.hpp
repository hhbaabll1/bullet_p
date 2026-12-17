#pragma once
#include <vector>
class btRigidBody;
class btTypedConstraint;
namespace three {
// Indexed by common shaft, native follower, migrated follower. Unit mass
// and inertia, coaxial X motion. Only the observed binary populates rounds.
struct Vel { double v[3],w[3]; };
struct Sweep { int iteration,driveRows,nativeRows; Vel before,after; };
struct Observer {
    const btRigidBody* bodies[3];
    const btTypedConstraint *drive,*native;
    std::vector<Sweep> rounds;
    bool valid;
};
extern Observer observer;
}
