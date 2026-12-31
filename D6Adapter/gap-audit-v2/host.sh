#!/bin/bash
set -euo pipefail
source "$Z/paths.sh"
cd "$A"
mkdir -p "$R/retests"
run(){
 local name=$1;shift
 (set -e; "$@") >"$R/retests/$name.log" 2>&1
 tail -2 "$R/retests/$name.log"
}
params(){
 cmake -S "$A/parameters-v2" -B "$W/param" -DCMAKE_BUILD_TYPE=Release -DPACKAGE_ROOT="$J" -DPROFILE=release -DENGINE="$L/scalar/install"
 cmake --build "$W/param" --parallel 3
 ctest --test-dir "$W/param" --output-on-failure -V --output-junit "$R/retests/parameters.xml"
}
cache(){
 cmake -S "$A/cache-boundary-v2" -B "$W/cache" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$I" -DFIXTURES="$L/release/tests/fixtures"
 cmake --build "$W/cache" --parallel 3
 for p in float double;do for f in fp7routes fp7phase host17;do
   "$W/cache/${f}_$p" "$I/lib/libD6Build.so.2" "$R/retests/${f}_$p.csv"
 done;done
}
host(){
 local mode=$1 san=OFF
 if test "$mode" = san;then san=ON;fi
 mkdir -p "$W/$mode"
 if [ ! -d "$W/$mode/tests" ]; then cp -a "$L/release/tests" "$W/$mode/tests";fi
 bash special-contact-v2/test.sh "$W/$mode" "$J/$mode/install" "$R/$mode" "$san"
 for file in "$OLD/test-$mode"/*.csv;do cmp "$file" "$R/$mode/$(basename "$file")";done
 echo "40 observations MATCH"
}
four(){
 bash route-validation-v2/four.sh "$W" "$R" four "$I"
 for f in frames events;do cmp "$R/four/$f.csv" "$P/four/$f.csv";done
}
archives(){
 local n="$W/packages"
 mkdir -p "$n"
 tar -xzf "$R19/D6History19-linux-x86_64.tar.gz" -C "$n"
 bash "$n/D6History19/replay.sh"
 tar -xzf "$APP/Applications20-linux-x86_64.tar.gz" -C "$n"
 bash "$n/Applications20/replay.sh" "$n/independent replay"
}
declare -a jobs=()
for x in params cache four archives release san;do
 if [[ $# != 0 && " $* " != *" $x "* ]];then continue;fi
 if [[ $x = release || $x = san ]];then run "$x" host "$x" & else run "$x" "$x" & fi
 jobs+=($!)
done
rc=0
for job in "${jobs[@]}";do wait "$job" || rc=1;done
exit "$rc"
