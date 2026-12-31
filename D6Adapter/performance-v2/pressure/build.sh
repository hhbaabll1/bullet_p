#!/usr/bin/env bash
# Reuse the validated runner. Change only the upper bound and scratch capacity.
set -euo pipefail
umask 077
S=$(cd "$(dirname "$0")/../fixed"; pwd -P)
W=$1
mkdir "$W" "$W/source"
W=$(realpath "$W")
test -f "${D6Q_PREFIX:-$2/../original/install}/include/d6q/loads.h"
cp "$S"/{build.sh,CMakeLists.txt} "$W/source/"
sed -e 's/changes\[128\]/changes[256]/' -e 's/z.n<=128/z.n<=256/' "$S/matrix.cpp" > "$W/source/matrix.cpp"
grep -qF 'D6OChange changes[256];' "$W/source/matrix.cpp"
grep -qF 'z.n<=256' "$W/source/matrix.cpp"
# Same thresholds and q/-q convention. Do not launch the main 96-grid runner.
{ echo 'import math'; sed -n '/^def errors(/,/^    return \[pos,rot,vel,spin,imp,first\]/p' "$S/run.py"; } >"$W/source/diagnostics.py"
grep -qF 'return [pos,rot,vel,spin,imp,first]' "$W/source/diagnostics.py"
bash "$W/source/build.sh" "$W/bin" "$2" "$3"
test -f "$W/bin/batch.client"
sha256sum "$W"/source/* "$S"/{build.sh,CMakeLists.txt,matrix.cpp,run.py} >>"$W/bin/inputs.sha256"
