#!/usr/bin/env bash
set -eu
cd "$1"
set -e
for k in acceptance-v2 history-v2 tree-v2 lifecycle-v2 contact-v2 tgs-v2 interleaved-v2 mode-one-v2 phase-v2 cache-v2 row-v2 backend-v2 preprocessing-v2 construction-v2 host-hooks-v1 original-v2 external-v2;do
(cd ../../"$k";sha256sum -c --quiet SOURCE.sha256);echo $k MATCH
done
bash ../build-retirement-20261218-40/runner/verify.sh --full
