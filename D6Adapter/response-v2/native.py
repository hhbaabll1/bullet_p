#!/usr/bin/env python3
"""Re-run the frozen Step 19 physical protocol with opted-in binary64 preparation."""
from pathlib import Path
import os, shutil, sys, subprocess as sp, hashlib, difflib, json, csv
if not __debug__:raise SystemExit('validation requires asserts')
w,r=map(lambda p:Path(p).resolve(),sys.argv[1:])
a=Path('/home/ai/wangky/physics/D6Adapter')
src=a/'acceptance-v2/numeric'
work=w/'live-native'
out=r/'native'
work.mkdir()
out.mkdir()
base=r/'numeric'
def run(*args,**kwargs):
    print(' '.join(map(str,args)),flush=True)
    sp.run(args,check=True,**kwargs)
for line in (r/'baseline.sha256').read_text().splitlines():
    key,n=line.split('  ',1)
    assert hashlib.sha256((r/n).read_bytes()).hexdigest()==key
    if Path(n).name not in {'double.csv','double.phase.csv','phase-deltas.csv','rows.csv','summary.json','comparisons.csv'}:
        shutil.copyfile(r/n,out/Path(n).name)
old=(src/'live.cpp').read_text()
x=old
for key,repl in [
    ('#include <d6t/host.h>','#include <d6t/host.h>\n#include <d6e/host.h>'),
    ('D6KHostV2 prepared{};','D6KHostV2 prepared{};\nD6EHostV2 effective{};'),
    ('OK(api.extension(advanced,D6K_EXT_HOST,D6K_ABI_V2,sizeof prepared,&prepared));',
     'OK(api.extension(advanced,D6K_EXT_HOST,D6K_ABI_V2,sizeof prepared,&prepared));\n    OK(api.extension(advanced,D6E_EXT_HOST,D6E_ABI_V2,sizeof effective,&effective));'),
    ('prepared.create(session,w,&d,sizeof d,0,&j)','effective.create(session,w,&d,sizeof d,0,D6E_NATIVE,&j)')]:
    assert x.count(key)==1,key
    x=x.replace(key,repl)
(work/'live.cpp').write_text(x)
(out/'driver.patch').write_text(''.join(difflib.unified_diff(old.splitlines(True),x.splitlines(True),'a/live.cpp','b/live.cpp')))
(work/'CMakeLists.txt').write_text('''cmake_minimum_required(VERSION 3.21)
project(Pair LANGUAGES CXX)
find_package(D6Construction 2 CONFIG REQUIRED)
add_executable(live_native live.cpp)
target_compile_options(live_native PRIVATE -ffp-contract=off)
target_link_libraries(live_native PRIVATE D6B::Host_double)
target_include_directories(live_native PRIVATE "/home/ai/wangky/physics/D6Adapter/tests")
''')
inst=w/'final/install'
run('cmake','-S',work,'-B',work/'bin','-DCMAKE_BUILD_TYPE=Release','-DCMAKE_PREFIX_PATH='+str(inst))
run('cmake','--build',work/'bin','--parallel','3')
with (out/'double.csv').open('x') as f,(out/'double.log').open('x') as log:
    run(work/'bin/live_native',inst/'lib/libD6Build.so.2',out/'double.phase.csv',stdout=f,stderr=log)
with (out/'check.log').open('x') as log:
    check=sp.run([sys.executable,'-B',src/'compare.py',out],stdout=log,stderr=sp.STDOUT)
(out/'numeric.rc').write_text(str(check.returncode)+'\n')
summary=json.loads((out/'summary.json').read_text())
assert check.returncode==int(bool(summary['unexpected']))
assert summary['phase']['double']['fields']==2688 and summary['samples']==15360
assert not any(summary['raw_differences'].values())
def read(p):
    return list(csv.DictReader(p.open()))
records=[]
for mode,path in [('compat',base),('native',out)]:
    rows=read(path/'phase-deltas.csv')
    for case in sorted({v['case'] for v in rows}):
        vals=[v for v in rows if v['case']==case and v['precision']=='double']
        for field in sorted({v['field'] for v in vals}):
            series=[v for v in vals if v['field']==field]
            records.append(dict(profile=mode,case=case,field=field,count=len(series),
                outside=sum(not int(v['inside']) for v in series),max_abs=max(float(v['absolute_error']) for v in series)))
with (out/'compare.csv').open('x',newline='') as f:
    writer=csv.DictWriter(f,fieldnames=list(records[0]))
    writer.writeheader();writer.writerows(records)
print('NATIVE',summary['phase']['double'],summary['unexpected'])
