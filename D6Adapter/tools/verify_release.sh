#!/usr/bin/env bash
set -euo pipefail
umask 077
A=$(cd "$(dirname "$0")/.." && pwd -P)
I=$1
[[ $I =~ ^step13-[[:alnum:]_-]+$ ]] || exit 2
R="$A/results/$I"
W="$A/build/$I"
[[ $(realpath "$R") == "$R" && $(realpath "$W") == "$W" ]] || exit 2
(cd "$A" && sha256sum --quiet -c "$R/source.sha256")
cd "$R"
sha256sum -c D6Adapter-step13.zip.sha256
tmp=$(mktemp -d "$W/full-XXXXXXXX")
mkdir "$tmp/unpacked archive" "$tmp/home"
unzip -q D6Adapter-step13.zip -d "$tmp/unpacked archive"
cd "$tmp/unpacked archive"
sha256sum -c D6Adapter-1.9.0-linux-x86_64.tar.gz.sha256
env -i HOME="$tmp/home" LC_ALL=C PATH=/usr/bin:/bin bash D6Adapter/tools/replay.sh "$tmp/replay output" |tee "$R/replay-$(basename "$tmp").log"
echo "PASS delivered archive, independent output in $tmp"
