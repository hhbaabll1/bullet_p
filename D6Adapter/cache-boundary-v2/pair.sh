set -eu -o pipefail
p=$1
t="$W/$p" o="$R/$p"
lib="$t/install/lib"
"$t/oc_paired" "$lib/libD6Original.so.2" "$lib/libD6Prep.so.1.0.0" "$o/paired.csv" || { tail -2 "$o/paired.csv";exit 1; }
