# Revolute: original PhysX CPU backend in Bullet

This optional backend uses the original PhysX 5.6.1 `PxRevoluteJoint` and CPU
`PxScene` solver, with either PGS or TGS. Its code lives in Bullet's tree, but
it links the libraries built from `/home/ai/wangky/physics/PhysX`. It is an
**independent scene backend**, not a replacement for Bullet's island solver.

## Three layers

| Layer | Existing Bullet-solved path | Native PhysX CPU path |
|---|---|---|
| Construction | `btPhysXRevoluteConstraint` / factory accepts Revolute parameters and frames | `btPhysXRevoluteNativeBridge::attach` creates shadow `PxRigidActor`s and the original `PxRevoluteJoint` |
| Conversion | `btBuildPhysXRevoluteRows`, `btCompletePhysXRevoluteRow` turn the category into Bullet rows | Bridge maps COM poses, velocities, mass/inertia, frames and parameters into PhysX API; PhysX's original Revolute shader and constraint preparation create native rows |
| Solve | `btSequentialImpulseConstraintSolver` solves those Bullet rows | `bridge.step()` invokes `PxScene::simulate/fetchResults`; PhysX PGS or TGS solves and integrates, then the bridge copies body state to Bullet |

The native path passes through `PxRevoluteJointCreate` and the original PhysX
constraint pipeline. It is not an emulation of PhysX formulas in Bullet's
sequential impulse solver.

`btPhysXRevoluteParameters` maps lower/upper angle, restitution, bounce
threshold, spring stiffness/damping, drive velocity, force limit, gear ratio,
limit enable, drive enable, free spin, force-versus-impulse drive cap, and
extended angular limits. The common settings map enable, break force/torque,
and per-endpoint inverse mass and inverse inertia scales. Frame conversion
accepts COM, actor and world frame spaces. The bridge supports live updates
of parameters, common settings and local frames, plus PhysX angle, velocity,
break state and force reporting. The force accessor reports PhysX's native
`PxConstraint::getForce` value when `m_outputForce` is enabled; native shader
rows that do not set `eOUTPUT_FORCE` can still make this value zero, including
a drive-only case. PhysX's `getVelocity()` is the nonnegative
magnitude of relative angular velocity, matching the existing adapter.

For an isolated rigid-body system, construct the bridge and step it instead
of stepping a Bullet world for the same bodies:

```cpp
btPhysXRevoluteParameters p;
p.m_limitEnabled = true;
p.m_lower = -btScalar(0.5);
p.m_upper = btScalar(0.5);
p.m_driveEnabled = true;
p.m_driveVelocity = btScalar(1.0);
btPhysXRevoluteNativeBridge solver(BT_PHYSX_NATIVE_CPU_TGS, gravity);
solver.attach(&bodyA, &bodyB, localFrameA, localFrameB, p);
for (int step = 0; step < count; ++step)
    solver.step(dt);
```

## Build and tests on 4090

PhysX source revision: `7845321d31fa3619917ebe127ab5e08e73de0bdb`
(5.6.1). Build the `linux-gcc-cpu-only-release` preset's `PhysX`,
`PhysXExtensions` and `PhysXCooking` targets first. On this checkout the
generator's shell scripts lack executable bits; the following commands avoid
changing source file modes:

```sh
cd /home/ai/wangky/physics/PhysX/physx
export PATH=/tmp/bullet-review-tools/cmake/data/bin:$PATH
source buildtools/packman/packman init
source buildtools/packman/packman pull dependencies.xml --platform linux-gcc-cpu-only
bash buildtools/packman/python.sh buildtools/cmake_generate_projects.py linux-gcc-cpu-only
make -C compiler/linux-gcc-cpu-only-release -j12 PhysX PhysXExtensions PhysXCooking
```

Then build Bullet:

```sh
/tmp/bullet-review-tools/cmake/data/bin/cmake \
  -S /home/ai/wangky/physics/bullet_p \
  -B /tmp/bullet-p-native-revolute-build \
  -DBUILD_UNIT_TESTS=ON -DBUILD_EXTRAS=OFF \
  -DBUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE=ON \
  -DPHYSX_SOURCE_ROOT=/home/ai/wangky/physics/PhysX
/tmp/bullet-review-tools/cmake/data/bin/cmake \
  --build /tmp/bullet-p-native-revolute-build \
  --target Test_PhysXRevoluteNativeBridge Test_PhysXRevoluteConstraint -j12
/tmp/bullet-review-tools/cmake/data/bin/ctest \
  --test-dir /tmp/bullet-p-native-revolute-build \
  -R '^PhysXRevolute(NativeBridge|Constraint)_' --output-on-failure
```

On 4090, the native-enabled float build passed 32/32 focused tests (20
existing and 12 new); the native double build passed 12/12 new tests; and
the default build without PhysX passed 20/20 existing tests. The new tests
exercise Bullet Hinge, Bullet-solved PhysX-style rows, native PGS and TGS,
world/dynamic and dynamic/dynamic attachments, frame and live updates,
enable/disable, free spin, force-versus-impulse drive caps, break and extended
limits, soft spring, restitution bounce, and the order-dependent shared-body
mix. For a force cap of 0.1 over 0.01 s, the PhysX drive produced about
0.111 rad/s; as an impulse cap it reached the 5 rad/s target. A limit with
0.8 restitution reversed an incoming 4 rad/s to about -3.2 rad/s.

The optional target is off by default, so regular Bullet builds do not need
PhysX installed. The 4090 build links x86_64 release static libraries.

## Mixing the three steps

| Construction → conversion → solver | Result |
|---|---|
| Bullet Hinge → Bullet rows → Bullet solver | Supported; baseline test |
| PhysX Revolute parameters → adapted Bullet rows → Bullet solver | Supported by the existing `btPhysXRevoluteConstraint`; it is **not** the PhysX solver |
| PhysX Revolute parameters → original PhysX shader/prep → PhysX PGS/TGS | Supported by the new native bridge for its attached rigid bodies |
| Bullet Hinge geometry → PhysX shader/prep → PhysX solver | A free-hinge subset is demonstrated: rotate both Bullet local joint frames so Bullet's free Z becomes PhysX's free X. Limits, motor settings, softness/bias and other Hinge-specific behavior need a category-specific translator; arbitrary Hinge objects are not losslessly supported. |
| PhysX native rows → Bullet solver, or Bullet solver rows → PhysX solver | Not directly interchangeable: the row storage, preprocessing, impulse limits, restitution/bias rules and iteration/integration state differ. Explicit row conversion would change semantics. |

The bridge owns a separate PhysX scene. Calling both `world.stepSimulation(dt)`
and `bridge.step(dt)` for one shared body advances it twice, and the outcome
depends on order. The shared-body test demonstrates this boundary. Joint
participation in a single Bullet/PhysX mixed island requires one coordinated
solver with a shared velocity/position state and one integration pass; this
bridge does **not** provide that. Independent bodies can use different backends
in a program, with each body's time interval owned by one backend.

## Scope and remaining integration work

- The native bridge currently holds one Revolute joint and zero, one or two
  ordinary Bullet rigid-body endpoints. It does not convert Bullet contacts,
  arbitrary collision shapes, articulation links or MultiBody state into a
  PhysX scene. Requests needing collision enabled, Bullet per-axis body factors
  or kinematic targets return an explicit unsupported status.
- PhysX uses 32-bit `PxReal`; Bullet double builds convert at the boundary.
  Bullet's `SIMD_INFINITY` drive and break-threshold sentinel maps explicitly
  to PhysX's largest finite float. Other out-of-range values are rejected.
  Bullet bodies' motion state, broadphase AABBs, contacts and island ownership
  are not driven by the bridge. The bridge is suitable for Revolute-only
  isolated body systems and backend comparison, not as a drop-in solver for an
  entire Bullet world.
- PhysX gravity/damping are applied inside `bridge.step()`. Do not also apply
  them to the same body with a Bullet world step over that interval.
- Extending this to mixed same-island simulation needs a world-step routing
  layer that gathers all relevant constraints and contacts, maps body states,
  solves one shared island and integrates once. PhysX TGS position state cannot
  be reproduced merely by applying a final velocity impulse to Bullet.

The original Bullet-solved MultiBody Revolute route remains available, but it
does not run the PhysX native PGS/TGS backend.
