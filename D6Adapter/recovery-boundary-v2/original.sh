set -eu -o pipefail
p=$1
t="$W/$p"
o="$R/$p"
arg=${2:-final}
dst="$o/$arg"
mkdir "$dst"
lib=$t/install/lib
export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1
cmake -S "$W/$p-src" -B "$t" > "$dst/configure.log"
cmake --build "$t" --parallel 4 --target lr_original >"$dst/build.log" 2>&1 || { grep -E 'error:|undefined reference|Error ' "$dst/build.log"|cut -c1-260|head -10;exit 1; }
for action in old normal fault;do
  path=$lib
  if [[ $action == old ]];then
    [[ $p == scalar ]] || continue
    path="$K/scalar17/install/lib"
  elif [[ $action == fault ]]; then path="$t/test-only";fi
  LD_LIBRARY_PATH="$path" "$t/lr_original" "$lib/libD6Prep.so.1.0.0" "$dst/$action.csv" "$action" >"$dst/$action.log" 2>&1 || { head -9 "$dst/$action.log";tail -1 "$dst/$action.csv";exit 1; }
  tail -1 "$dst/$action.log"
done
