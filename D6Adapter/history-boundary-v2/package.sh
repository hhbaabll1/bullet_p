#!/usr/bin/env bash
set -euo pipefail
stage=$(mktemp -d "$W/package.XXXXXX")
sdk=$stage/D6History19
mkdir -p "$sdk/examples" "$stage/relocated sdk"
cp "$S"/{check59,edge59,native59,group59}.cpp "$sdk/examples/"
cp "$S/replay.sh" "$sdk/"
cp "$S/USAGE.md" "$sdk/"
for p in scalar simd;do
  ins="$W/$p/install"
  out="$sdk/$p"
  mkdir -p "$out"/{bin,libexec,share/d6history,reference}
  cp -a "$ins"/{include,lib} "$out/"
  cp -a "$ins/bin/history_example" "$out/bin/"
  cp -a "$ins/share/d6history/example" "$out/share/d6history/"
  cp -a "$ins/libexec/d6-history-newton" "$out/libexec/"
  cp "$R/$p/checks"/{check59,edge59,native59,group59}.csv "$R/$p/evidence/user.csv" "$out/reference/"
  test -x "$out/lib/d6-history-fp32"
  if grep -aFq "test backend aborted" "$out/lib/d6-history-fp32";then exit 4;fi
  grep -aFq "test backend aborted" "$W/$p/fault/d6-history-fp32"
  (cd "$out" && find . -type l -printf '%p -> %l\n') > "$out/symlinks.txt"
done
(cd "$sdk";find . -type f ! -name SDK.sha256 -print0 | LC_ALL=C sort -z | xargs -0 sha256sum >SDK.sha256)
tar -C "$stage" -czf "$R/D6History19-linux-x86_64.tar.gz" D6History19
tar -C "$stage/relocated sdk" -xzf "$R/D6History19-linux-x86_64.tar.gz"
bash "$stage/relocated sdk/D6History19/replay.sh" >"$R/replay.log" 2>&1 || { tail -12 "$R/replay.log";exit 1; }
grep REPLAY "$R/replay.log"
