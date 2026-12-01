# Native Bullet cart + double-pendulum run

Input: `/home/ai/wangky/physics/DoubleDataWithControl_1_Dt_0_0001.mat`, exported to
`/home/ai/wangky/physics/double_pendulum.csv`.

Output: `/home/ai/wangky/physics/native_cart_double_pendulum.csv` (one header plus
770001 sample rows, 164 MB). Simulated from 0 to 76.9999 s at the reference
timestamps. The single exact duplicate measurement at 71.8468 s is retained
without advancing the simulation twice.

The output has no non-finite values. The cart traveled from approximately
-0.0500023 to +0.0500023 m, following the declared 0.05 m, 0.5 Hz sinusoidal
motor target. The maximum of the two hinge-anchor errors was 2.21361e-6 m.

At the last recorded time, the values are:

| Quantity | Reference | Native Bullet |
| --- | ---: | ---: |
| First absolute link angle | 3.45978401414 | -0.158193136782 |
| Second absolute link angle | 3.99638567999 | 37.9395835422 |
| First link angular velocity | 3.45483063078 | -3.67121434212 |
| Second link angular velocity | 4.11335340613 | -3.31456208229 |

These differences cannot be attributed to Bullet's constraint solver. The
published MAT file does not provide the cart trajectory, motor force or
controller input. The cart drive and mass in this executable are explicit
assumptions, and the double pendulum is sensitive to mismatched input and
initial/calibration parameters. The CSV records the native Bullet result and
the measured reference at each available timestamp; it is not a validated
reproduction of the controlled experiment.
