#!/usr/bin/env bash
# Run from the extracted SDK. The one argument is a NEW scratch directory.
set -euo pipefail
export LC_ALL=C.UTF-8 PYTHONDONTWRITEBYTECODE=1
unset LD_LIBRARY_PATH LD_PRELOAD CPATH C_INCLUDE_PATH CPLUS_INCLUDE_PATH LIBRARY_PATH CMAKE_PREFIX_PATH D6B_HOST_ROOT D6B_HOOK_PREFIX
S=$(cd "$(dirname "$0")";pwd -P)
[[ $# == 1 ]] || { echo "usage: bash verify.sh NEW_DIRECTORY" >&2; exit 2; }
mkdir "$1"
W=$(cd "$1";pwd -P)
cd "$W"
(cd "$S";sha256sum --quiet -c SHA256SUMS)
python3 -B - "$S" <<'PY'
import json,sys,os
from pathlib import Path
p=Path(sys.argv[1])
assert json.loads((p/'LINKS.json').read_text())=={str(k.relative_to(p)):os.readlink(k) for k in p.rglob('*') if k.is_symlink()}
PY
rc=0
for p in tree public2;do
    cmake -S "$S/client" -B "$W/$p" -DCMAKE_BUILD_TYPE=Release -DPACKAGE_ROOT="$S" -DD6_PROFILE="$p" -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF -DCMAKE_FIND_USE_SYSTEM_PACKAGE_REGISTRY=OFF > "$p.configure.log" 2>&1
    cmake --build "$W/$p" --parallel 5 >"$p.build.log" 2>&1
    ctest --test-dir "$W/$p" -j3 --output-on-failure --output-junit "$W/$p.xml" > "$p.tests.log" 2>&1 || rc=1
    tail -4 "$p.tests.log"
done
(cd "$S";sha256sum --quiet -c SHA256SUMS)
exit "$rc"
