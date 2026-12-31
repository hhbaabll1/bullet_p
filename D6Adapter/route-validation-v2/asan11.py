#!/usr/bin/env python3
"""Build the same validation client using the checked tree's ABI and flags."""
import json, os, shlex, subprocess, sys
from pathlib import Path

w, r = (Path(v).resolve(strict=True) for v in sys.argv[1:])
b, d, out = w/'checked', w/'four_checked', r/'four_checked'
src = Path(__file__).resolve().with_name('four.cpp')
d.mkdir()
out.mkdir()
if not __debug__:
    raise RuntimeError('assertions required')
stamp = "CMakeFiles/fp9state_double.dir/"
record, = (x for x in json.loads((b/'compile_commands.json').read_text()) if stamp in x['command'])
compile_cmd = shlex.split(record['command'])
obj = str(d/'four.o')
link = shlex.split((b/stamp/'link.txt').read_text())
link = [x for x in link if not x.startswith('-Wl,--dependency-file=')]
origin = compile_cmd[compile_cmd.index('-o')+1]
assert '-fsanitize=address,undefined' in compile_cmd and '-fsanitize=address,undefined' in link
assert compile_cmd[-1].endswith('/fp9state.cpp') and origin.endswith('fp9state.cpp.o')
compile_cmd[-1] = str(src)
compile_cmd[compile_cmd.index('-o')+1] = obj
link[link.index(origin)] = obj
link[link.index('-o')+1] = str(d/'four')
os.environ.update(ASAN_OPTIONS='detect_leaks=1:halt_on_error=1', UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1')
for cmd in [compile_cmd,link,list(map(str,[d/'four',b/'mapping/base/libD6Build.so.2.0.0',out/'frames.csv',out/'events.csv']))]:
    print(shlex.join(cmd),flush=True)
    subprocess.run(cmd,check=True,cwd=b)
