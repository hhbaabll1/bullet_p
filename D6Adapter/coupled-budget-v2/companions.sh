#!/bin/bash
set -euo pipefail
export Z=$W/companions J=$W I=$W/release/install
mkdir -p "$Z/budget"
cp "$Z22/budget/mixed_extra.inc" "$Z/budget/"
python3 - <<'PY'
from pathlib import Path
import os
a=Path(os.environ['Z22'])/'budget/mixed.py'
s=a.read_text()
x='{Run test(h,z);test.runGrid();test.close();}'
assert s.count(x)==1 and s.count("cpp=w/'mixed.cpp';cpp.write_text(t)")==1
s=s.replace(x,'{Run test(h,z);{d6block::Scope guard(*test.host);test.runGrid();REQUIRE_FP(!guard.counts.blocks);}test.close();}')
s=s.replace("cpp=w/'mixed.cpp';cpp.write_text(t)",r"cpp=w/'mixed.cpp';cpp.write_text('#include <d6block/solve.hpp>\n'+t)")
(Path(os.environ['Z'])/'budget/mixed.py').write_text(s)
PY
bash "$Z22/budget/mixed.sh"
cmp "$R22/loaded/budget/mixed.csv" "$R/budget/mixed.csv"
echo 'Loaded matrix identical with scope active (all soft-drive cases bypassed)'
