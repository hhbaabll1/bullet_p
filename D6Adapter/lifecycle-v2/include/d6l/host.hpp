#pragma once
#include <d6l/host.h>
#include <d6x/host.hpp>
#include <BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h>
namespace d6x {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
// Register the coupling on this world's TGS route first. The caller owns
// its lifetime. Pass two zero handles to disconnect explicitly. Removing the
// registered coupling from this world also clears its borrowed D6 slots.
D6Status couple(D6XHandle world,btPhysXCouplingConstraint& link,
                D6XHandle first,D6XHandle second) noexcept;
}
}
