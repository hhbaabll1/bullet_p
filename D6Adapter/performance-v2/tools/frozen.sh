#!/usr/bin/env bash
R=$1
A=/home/ai/wangky/physics/D6Adapter
set -eu
F=step01-20261215-122702-3tByYx
exe="$A/build/$F/d6/bridge/PhysXBridgePgsBenchmark"
mkdir "$R/frozen"
cd "$R/frozen"
date -Is >environment
lscpu >>environment
c++ --version >>environment
cat /proc/loadavg >>environment
sha256sum "$exe" >original.sha256
cp "$A/results/$F/perf/run1.csv" sealed.csv
for c in check first-step-check;do taskset -c 2 "$exe" --"$c" >"$c.csv" 2>"$c.log"; done
for i in 1 2;do taskset -c 2 "$exe" --run --joints=8,32,128 --samples=5 --warmup=8 --frames=32 >run$i.csv 2>run$i.log;done
cat /proc/loadavg >>environment
sha256sum --quiet -c original.sha256
tail -3 run2.log
cd "$R"
