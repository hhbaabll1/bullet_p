#!/usr/bin/env bash
# Assemble immutable artifacts and exercise the unpacked SDK, without either source tree on the include path.
set -euo pipefail
umask 077
A=$(cd "$(dirname "$0")/.." && pwd -P)
B=$(realpath "$A/../bullet_p")
H="$B/build/native-complex-20261215"
I=$1
[[ $I =~ ^step13-[[:alnum:]_-]+$ ]] || exit 2
W="$A/build/$I";R="$A/results/$I"
C=${D6_CMAKE_BIN:-/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin}
[[ $(realpath "$R") == "$R" && $(realpath "$W") == "$W" ]] || exit 2
test -s "$R/finished.txt"
L="$R/sdk"
root="$W/D6Adapter-1.9.0"
mkdir "$L" "$root"
mkdir -p "$root"/{lib,host/include,licenses}
cp -r "$A/packaging/." "$root/"
cp "$A/examples/"*.{cpp,hpp} "$root/examples/"
chmod 755 "$root/smoke.sh"
cp "$W/install/prep/share/D6Adapter/licenses/"* "$root/licenses/"
cp "$B/LICENSE.txt" "$root/licenses/bullet_p-LICENSE.txt"
cp -R "$W/install/float/include" "$root/"
diff -r "$root/include" "$W/install/double/include"
diff -r "$root/include" "$A/include"
cp "$W/install/prep/lib/libD6Prep.so.1.0.0" "$root/lib/"
for m in float double; do
    mkdir "$root/lib/$m"
    cp "$W/install/$m/lib/d6adapter/$m/libD6Adapter.a" "$root/lib/$m/"
    for lib in LinearMath BulletCollision BulletDynamics; do
        cp "$H/$m/src/$lib/lib$lib.a" "$root/lib/$m/"
    done
done
cd "$B/src"
find LinearMath BulletCollision BulletDynamics Bullet3Common -type f \( -name '*.h' -o -name '*.hpp' -o -name '*.inl' \) -print0 |
 xargs -0 cp --parents -t "$root/host/include"
cp btBullet*Common.h "$root/host/include/"
cd "$root"
find . -type l -print -quit | grep . && exit 1
find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS
cp SHA256SUMS "$L/sdk.sha256"
archive=D6Adapter-1.9.0-linux-x86_64.tar.gz
tar -C "$W" --sort=name --owner=0 --group=0 --numeric-owner -czf "$R/$archive" D6Adapter-1.9.0
(cd "$R" && sha256sum "$archive" > "$archive.sha256")
tmp=$(mktemp -d "$W/relocation.XXXXXXXX")
mkdir "$tmp/new location" "$tmp/home"
tar -xzf "$R/$archive" -C "$tmp/new location"
sdk="$tmp/new location/D6Adapter-1.9.0"
out="$tmp/build outside"
cd "$sdk"
sha256sum --quiet -c SHA256SUMS
env -i PATH="$C:/usr/bin:/bin" HOME="$tmp/home" LC_ALL=C bash ./smoke.sh "$out" >"$L/smoke.log" 2>&1 || { tail -28 "$L/smoke.log"; exit 1; }
for m in float double; do
    mkdir "$L/$m"
    cp "$out/$m/"{compile_commands.json,results.xml} "$L/$m/"
    find "$out/$m/CMakeFiles" \( -name link.txt -o -name '*.o.d' \) -type f -exec cat {} + >"$L/$m/inputs.txt"
    if grep -F -e "$B/" -e "$(dirname "$A")/D6/" -e "$A/include/" -e "$A/src/" -e "$W/install/" "$L/$m/"{inputs.txt,compile_commands.json};then exit 1;fi
    readelf -d "$out/$m/three" "$sdk/lib/libD6Prep.so.1.0.0" >"$L/$m/elf.txt"
    if grep -E 'RPATH|RUNPATH|Shared library: .*D6' "$L/$m/elf.txt";then exit 1;fi
done
if "$C/cmake" -S examples -B "$tmp/wrong" -DD6Adapter_DIR="$sdk/cmake" -DD6_PRECISION=half >"$L/wrong.log" 2>&1;then exit 1;fi
grep -q 'Set D6_PRECISION' "$L/wrong.log"
sha256sum --quiet -c SHA256SUMS
grep '100% tests passed' "$L/smoke.log"
cat "$R/$archive.sha256"
echo "PASS relocated SDK" >"$L/result.txt"
