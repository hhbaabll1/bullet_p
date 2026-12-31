#!/bin/bash
set -euo pipefail
unset D6_ORDER_OFF
i=$W/release/install
mkdir -p "$R/raw-four" "$R/off-raw"
c++ -O3 -DNDEBUG -std=c++17 -DBT_USE_DOUBLE_PRECISION -DD6_HOST_BYTES=8 -ffp-contract=off -pthread -isystem "$i/include" -isystem "$i/host/include" -isystem "$W/deps/src" "$W/consumer/raw.cpp" "$i/lib/libD6BuildHost_double.a" "$i/host/lib/double/libBulletDynamics.a" "$i/host/lib/double/libBulletCollision.a" "$W/deps/build/native-complex-20261215/double/src/LinearMath/libLinearMath.a" -ldl -o "$W/release/raw"
D6_ORDER_OFF=1 "$W/release/raw" "$i/lib/libD6Build.so.2" "$R/off-raw/frames.csv" "$R/off-raw/events.csv" >"$R/off-raw.log"
for x in frames events;do cmp "$R/off-raw/$x.csv" "$R22/four/$x.csv";done
"$W/release/raw" "$i/lib/libD6Build.so.2" "$R/raw-four/frames.csv" "$R/raw-four/events.csv" >"$R/raw-four.log"
tail -1 "$R/raw-four.log"
python3 -B "$S4/combined.py" >"$R/combined.log" 2>&1
tail -1 "$R/combined.log"
