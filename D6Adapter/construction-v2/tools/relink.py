"""Reuse Step 5's sealed test runner with only the library paths redirected."""
from pathlib import Path
import sys
original,dest=map(Path,sys.argv[1:])
text=original.read_text()
for a,b in [
    ('file=w/file.name',"""file=lib.parent/'d6-external-v2-step05-20261218-1716/r11/install/lib'/p.name/file.name
                elif file.name=='libD6Adapter.a':
                    file=w.parent/('libD6BuildHost_'+p.name+'.a')"""),
    ('        cmd.append(a)','        cmd.append(str(w.parent/"libD6Build.so.2.0.0") if path==so else a)')]:
    assert text.count(a)==1
    text=text.replace(a,b)
with dest.open('x') as f:f.write(text)
