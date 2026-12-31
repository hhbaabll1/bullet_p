"""Relink each registered consumer into a private CTest tree against the selected archive."""
import sys,shlex,subprocess as sp,shutil
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
T,P,W,R=map(Path,sys.argv[1:])
assert T.resolve()==T and P.resolve()==P and W.resolve()==W and not W.exists()
R.mkdir()
shutil.copytree(T,W,symlinks=True,ignore=shutil.ignore_patterns('CMakeFiles','Testing','install','consumer','*.pairs','CMakeCache.txt','DartConfiguration.tcl'))
for f in W.rglob('CTestTestfile.cmake'):
    assert not f.is_symlink()
    f.write_text(f.read_text().replace(str(T),str(W)))
for p in ('float','double'):
    a='libD6BuildHost_'+p+'.a'
    shutil.copyfile(P/'install/lib'/a,W/'mapping/base'/a)
assert (P/'install/lib/libD6Build.so.2').read_bytes()==(T/'install/lib/libD6Build.so.2').read_bytes()
jobs=[]
for recipe in T.rglob('link.txt'):
    if recipe.relative_to(T).parts[0] in ['consumer','install']:continue
    args=shlex.split(recipe.read_text())
    if '-o' not in args:continue
    if not any(arg.endswith(('libD6BuildHost_float.a','libD6BuildHost_double.a')) for arg in args):continue
    assert '-o' in args and Path(args[0]).name in ['c++','cc']
    wd=recipe.parents[2]
    key=args.index('-o')+1
    tgt=(wd/args[key]).resolve().relative_to(T)
    assert (W/tgt).is_file() and (W/tgt).resolve()==W/tgt
    args[key]=str(W/tgt)
    cmd=[]
    for arg in args:
        if arg.startswith('-Wl,--dependency-file='):continue
        if arg.endswith(('libD6BuildHost_float.a','libD6BuildHost_double.a')):arg=str(P/'install/lib'/Path(arg).name)
        if arg.endswith(('libBulletDynamics.a','libBulletCollision.a','libLinearMath.a')):
            p='double' if any('libD6BuildHost_double.a' in x for x in args) else 'float'
            lib=Path(arg).name
            arg=str(P.parent/'deps/build/native-complex-20261215'/p/'src/LinearMath'/lib if lib=='libLinearMath.a' else P/'install/host/lib'/p/lib)
            assert Path(arg).is_file(),arg
        cmd.append(arg)
    jobs.append((cmd,wd))
def relink(t):
    cmd,wd=t
    sp.run(cmd,cwd=wd,check=True)
with (R/'commands.log').open('x') as out:
    for cmd,wd in jobs:print(wd,shlex.join(cmd),file=out)
assert len(jobs)>80
with ThreadPoolExecutor(6) as pool:list(pool.map(relink,jobs))
print('Relinked',len(jobs),'consumers')
import json
inventory=sp.check_output(['ctest','--show-only=json-v1'],cwd=W,text=True)
(R/'inventory.json').write_text(inventory)
tests=json.loads(inventory)['tests']
assert len(tests)==184
for case in tests:
    assert str(T)+'/' not in ' '.join(case['command'])
    cmd=case['command']
    if cmd[0]=='/usr/bin/python3.12':
        assert cmd[1].endswith('/row-v2/tests/compare.py') and all(Path(p).is_relative_to(W) for p in cmd[2:4])
    elif cmd[0]=='/home/ai/wangky/physics/D6Adapter/build/d6-external-v2-step04-20261218-1650/r07/extras':
        pass  # The frozen independent original oracle is intentionally external.
    else:assert Path(cmd[0]).is_relative_to(W),case['name']
with (R/'ctest.log').open('x') as f:
    sp.run(['ctest','-j4','--output-on-failure','--output-junit',R/'results.xml'],cwd=W,stdout=f,stderr=sp.STDOUT,check=True)
assert '100% tests passed out of 184' in (R/'ctest.log').read_text()
print('184/184')
