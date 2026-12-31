#!/bin/bash
set -euo pipefail
export W=$W/accepted R=$R/accepted TMPDIR=$W/accepted/tmp
for tag in default relative64 grid32;do
 python3 -B "$S/grid.py" "$tag" >"$R/$tag.log" 2>&1
 for x in "$R/$tag/"*-grid;do
  old="$N/$tag/$(basename "$x")"
  for f in observations.csv trials.csv seeds.json;do cmp "$old/$f" "$x/$f";done
  cmp <(gzip -cd "$old/frames.csv.gz") <(gzip -cd "$x/frames.csv.gz")
  echo "$tag $(basename "$x") byte-identical"
 done
done
