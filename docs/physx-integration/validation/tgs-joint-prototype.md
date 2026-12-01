# Same-world TGS joint prototype: scope and validation

2026-11-18 update: this page preserves the initial prototype validation. Current four-category rigid TGS semantics, kinematics, feedback, shared archive and the new SDK evidence are documented in [ordinary-joints-tgs.md](../ordinary-joints-tgs.md). Its no-contact/no-kinematics restriction and missing-writeback statements below describe the old stage, not the current code. Contacts in a mixed world are still solved by Bullet. General numerical parity is not established; the new report preserves two failing Distance autonomous rollout cases.

This was an **experimental scalar adaptation** of the PhysX 5.6.1 CPU TGS 1D joint path, not a complete copy of the PhysX TGS backend. Do not describe it as full native PhysX TGS or use it as a replacement for a production PhysX scene yet.

`btPhysXTgsDynamicsWorld` steps rigid bodies in a Bullet world with position substeps and velocity iterations. Its category-neutral row provider is `btTypedConstraint::getPhysXTgsJointRows`; Distance, Fixed, and Revolute currently implement it. The rows are built from the PhysX-inspired category adapters *before* Bullet's sequential-impulse backend conversion. The world prepares response, spring, hard-limit, bounce, and drive coefficients and solves all supported rows against the same Bullet rigid bodies. The target links without any PhysX library when `BUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE=OFF`.

For CPU TGS joint preparation, the default island bias coefficient follows `DyTGSDynamics.cpp`: `2 / sqrt(positionIterations)`. `setTgsBiasCoefficient` explicitly overrides it. The coefficient used for joint ERP is half this value, following `DyTGSContactPrep.cpp`.

The path currently accepts only rigid-body Distance, Fixed, and Revolute joints. It explicitly returns `BT_CONSTRAINT_UNSUPPORTED` for contacts, kinematic bodies, and unadapted joint types. Initial mass-metric joint-row orthogonalization and the in-iteration angular re-orthogonalization of linear equality rows are adapted, but several PhysX preprocessing flags and the exact inertia/momocity representation remain unported. Articulations, contact/friction rows, all PhysX body integration details, full force/torque writeback and breakage equivalence, warm starting, stabilization and performance parity remain to be ported and validated. Rows from future categories can use the interface, but cannot be assumed correct until their own parity tests pass.

Validation on 4090: all 77 unit tests pass in a full build with Extras enabled and the native bridge disabled. That includes 53 pre-existing category tests and nine `PhysXTgsWorld_*` tests. The opt-in TGS path runs a mixed Distance/Fixed/Revolute scene, separate active-row tests, and Revolute limit, drive, soft limit, restitution, and free-spin tests. In two single-Revolute oracle scenarios, PhysX native TGS produces a final drive angle of approximately 0.20 rad and limit angle of 0.25 rad; this adaptation produces 0.20 and 0.25000024 rad. These cases do not establish general parity. A deliberately inconsistent Fixed-plus-Distance geometry produced a large response and exposed coupled-joint robustness limits; it was not used as a passing acceptance criterion.

Build and run:

```sh
cmake -S . -B /tmp/bullet-p-tgs-build -DBUILD_UNIT_TESTS=ON \
  -DBUILD_EXTRAS=OFF -DBUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE=OFF
cmake --build /tmp/bullet-p-tgs-build --target Test_PhysXTgsWorld
ctest --test-dir /tmp/bullet-p-tgs-build -R '^PhysXTgsWorld_' --output-on-failure
```

Use `btPhysXTgsDynamicsWorld` instead of `btDiscreteDynamicsWorld`, add supported rigid constraints, and call `stepSimulation` as usual. Check `getTgsStatus()` after every step; `stepSimulation` returns `-1` for unsupported features. The world is opt-in and the ordinary Bullet solver path remains available.
