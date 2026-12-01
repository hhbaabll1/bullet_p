# Native Bullet cart and double pendulum

This executable builds a cart sliding on the X axis with a native
`btSliderConstraint` and two pendulum links joined by native
`btHingeConstraint` objects. It uses `btDiscreteDynamicsWorld` and
`btSequentialImpulseConstraintSolver` only; no PhysX path is involved.

The initial two absolute link angles and angular velocities come from the
first row of the real experimental CSV. The link masses, centers of mass,
inertias and viscous hinge damping come from the authors'
`EstimatedParameters_DoublePendulum.mat`. Those estimates were fitted on
fixed-cart free-swing trials. The public controlled-cart MAT files contain
only `Time`, `Theta1`, `Theta2`, `dTheta1`, `dTheta2` and `dt`; they do **not**
contain the cart trajectory or motor command, despite the folder description.
Cart mass (1 kg) and the motor trajectory (0.05 m, 0.5 Hz sinusoid) are
declared assumptions. Consequently the reference and Bullet curves are
aligned by time, but differences are **not** a solver-accuracy benchmark or
an exact replay of the published experiment.

From the `bullet_p` repository root on the 4090 machine:

```sh
python3 /home/ai/wangky/physics/read_double_pendulum.py \
  --csv /home/ai/wangky/physics/double_pendulum.csv

cmake -S . -B /home/ai/wangky/physics/bullet_p_cart_build \
  -DBUILD_UNIT_TESTS=ON -DBUILD_BULLET2_DEMOS=OFF \
  -DBUILD_BULLET3=OFF -DBUILD_EXTRAS=OFF -DBUILD_PYBULLET=OFF
cmake --build /home/ai/wangky/physics/bullet_p_cart_build \
  --target Test_NativeCartDoublePendulum -j 8

/home/ai/wangky/physics/bullet_p_cart_build/test/NativeCartDoublePendulum/Test_NativeCartDoublePendulum \
  /home/ai/wangky/physics/double_pendulum.csv \
  /home/ai/wangky/physics/native_cart_double_pendulum.csv
```

The optional fourth argument limits the run duration in seconds, e.g. `1`
for a quick check. The fifth and sixth arguments set cart sinusoid amplitude
in meters (at most 0.08) and frequency in Hz. The output includes every
reference sample, Bullet link angles/velocities, Bullet cart position/velocity,
the commanded cart trajectory, and the two hinge-anchor errors. Link angles
are unwrapped and both links use the authors' downward-zero absolute-angle
convention. The second Bullet hinge's relative angle is `Theta2 - Theta1`.
The first controlled-cart file has one exact duplicate sample at 71.8468 s;
the executable preserves both records while advancing Bullet only once at
that timestamp.
