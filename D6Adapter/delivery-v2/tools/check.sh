#!/usr/bin/env bash
set -euo pipefail
A=/home/ai/wangky/physics/D6Adapter
[[ "$1" == before || "$1" == after || "$1" == final ]]
bash "$A/performance-v2/tools/check.sh" "$PWD"
(cd "$A/performance-v2";python3 -B tools/verify.py)
for root in D6 bullet_p;do (cd "$A/../$root";git rev-parse HEAD;git status --porcelain=v1 -uall|sha256sum; find . -not -path './.git/*' -not -path './build/*' -type f \( -name CMakeLists.txt -o -name '*.cmake' \) -print0|sort -z|xargs -0 sha256sum|sha256sum);done >"$1.git"
if [[ $1 != before ]];then cmp before.git "$1.git";echo 'BOTH GIT + BUILD CONFIG UNCHANGED';fi
