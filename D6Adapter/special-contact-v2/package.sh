#!/usr/bin/env bash
# Run with absolute paths to this step's build and evidence roots.
set -euo pipefail
S=$(cd "$(dirname "$0")";pwd -P)
W=$1 R=$2
p="$W/standalone"
mkdir "$p"
mkdir "$p/sdk" "$p/sdk/tree"
cp -a "$W/release/install" "$p/sdk/tree/"
cp -a "$W/deps" "$p/sdk/"
cp -a "$W/release/tests" "$p/"
cp "$S/test.sh" "$S/USAGE.md" "$S/HANDOFF.md" "$p/"
cat >"$p/replay.sh" <<'EOS'
#!/usr/bin/env bash
set -euo pipefail
base=$(cd "$(dirname "$0")";pwd -P)
cd "$base"
sha256sum --quiet -c SDK.sha256
proj=$(mktemp -d "$base/verification.XXXXXXXX")
cp -a tests "$proj/"
bash "$base/test.sh" "$proj" "$base/sdk/tree/install" "$proj/results"
echo "Output $proj/results"
EOS
(cd "$p";find . -type f ! -name SDK.sha256 -print0 | LC_ALL=C sort -z |xargs -0 sha256sum >SDK.sha256)
tar -C "$p" -czf "$R/D6S-Linux-x86_64.tar.gz" .
r="$W/release relocated"
mkdir "$r"
tar -C "$r" -xzf "$R/D6S-Linux-x86_64.tar.gz"
bash "$r/replay.sh" >"$R/replay.log" 2>&1 || { tail -15 "$R/replay.log";exit 1; }
cp -a "$r"/verification.*/results "$R/relocated"
tail -4 "$R/replay.log"
