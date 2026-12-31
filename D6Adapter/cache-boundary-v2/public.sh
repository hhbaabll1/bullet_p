set -eu -o pipefail
p=$1
t="$W/$p" o="$R/$p"
lib="$t/install/lib"
provider="$lib/libD6Prep.so.1.0.0"
if [[ "$p" == scalar17 ]];then LD_LIBRARY_PATH="$U/lib" "$t/oc_public" "$provider" "$o/before.csv" old;fi
for arg in normal fault;do
  if [[ $arg == normal ]];then libs=$lib;else libs=$t/test-only;fi
  LD_LIBRARY_PATH="$libs" "$t/oc_public" "$provider" "$o/$arg.csv" "$arg" || { tail -3 "$o/$arg.csv";exit 1; }
done
for arg in position velocity capture;do
  LD_LIBRARY_PATH="$t/seed-fault" "$t/oc_public" "$provider" "$o/$arg.csv" "$arg" || { tail -4 "$o/$arg.csv"; exit 1; }
done
