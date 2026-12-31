#!/usr/bin/env bash
set -euo pipefail
S=$(cd "$(dirname "$0")";pwd -P)
A=/home/ai/wangky/physics/D6Adapter
(cd "$A/original-v2";sha256sum --quiet -c SOURCE.sha256)
[[ $2 == "$A/build/"* && $(realpath -m "$2") == "$2" && ! -e "$2-source" ]]
python3 -B "$S/overlay.py" "$A/original-v2" "$2-source" "$2.patch"
bash "$2-source/tools/test.sh" "$@"
cp "$2.patch" "$1/ipc.patch"
