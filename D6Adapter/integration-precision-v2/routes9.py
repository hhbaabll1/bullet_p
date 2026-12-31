"""Run original integration fixtures through the opt-in paired driver."""
import csv,json,sys,shlex,subprocess as sp,difflib
from pathlib import Path
if not __debug__:raise RuntimeError('assertions required')
w,r=map(lambda z:Path(z).resolve(),sys.argv[1:3])
s=Path(__file__).resolve().parent
a=Path('/home/ai/wangky/physics/D6Adapter')
tree=w/'final'
tag=sys.argv[3] if len(sys.argv)>3 else 'paired-routes'
out=r/tag
src=w/tag
out.mkdir()
src.mkdir()
import re
cases=dict(friction='contact',islands='contact',rollback='lifecycle',platform='lifecycle',
           seeds='interleaved',transition='phase',transmission='mode-one')
patch=[]
for name in ['fixture']+list(cases):
    file=w/'final/world_fixture.hpp' if name=='fixture' else a/(cases[name]+'-v2/tests')/(name+'.cpp')
    old=file.read_text()
    x='#include <d6v/host.h>\n'+old
    x=x.replace('D6KHostV2 k{};','D6KHostV2 k{}; D6JHostV2 pj{}; D6VHostV2 ph{}; D6WHostV2 pw{};')
    x=x.replace('OK(api.extension(session,D6K_EXT_HOST','''OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof pj,&pj));
    OK(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof pw,&pw));
    OK(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof ph,&ph));
    OK(api.extension(session,D6K_EXT_HOST''')
    x=re.sub(r'\bk\.create\(([^;\n]+?),0,&',r'pj.create(\1,0,sizeof(btScalar)==8?D6J_HOST64:D6J_SOURCE32,&',x)
    x=x.replace('cache.configure(','pw.configure(')
    x=re.sub(r'\b(?:phases|t)\.step\(', 'ph.step(',x)
    if name=='rollback':
        x=x.replace('CHECK(phases.read(w,j,&trace,sizeof trace)==D6X_NO_SAMPLE);',
              'CHECK(phases.read(w,j,&trace,sizeof trace)==D6X_NO_SAMPLE); D6VTraceV2 h8{};CHECK(ph.read(w,j,&h8,sizeof h8)==D6X_NO_SAMPLE);')
    if name!='fixture':
        assert 'ph.step(' in x and 'D6V_EXT_HOST' in x
    assert 'k.create(' not in x
    (src/file.name).write_text(x)
    patch.extend(difflib.unified_diff(old.splitlines(True),x.splitlines(True),'a/'+file.name,'b/'+file.name))
here=Path(__file__).resolve().parent
g=(a/'phase-precision-v2/fp8feedback.cpp').read_text().split('    void solve(')[0].replace('D6H','D6V').replace('d6h/','d6v/')+'    };\n'+'}\n'+(here/'guard.inc').read_text()
(src/'guard.cpp').write_text(g)
cases['guard']='precision'
(out/'routes.patch').write_text(''.join(patch))
(src/'CMakeLists.txt').write_text('''cmake_minimum_required(VERSION 3.21)
project(Workers LANGUAGES CXX)
find_package(D6Construction 2 CONFIG REQUIRED)
foreach(p float double)
  foreach(n '''+' '.join(cases)+''')
    add_executable(${n}_${p} ${n}.cpp)
    target_compile_options(${n}_${p} PRIVATE -ffp-contract=off)
    target_link_libraries(${n}_${p} PRIVATE D6B::Host_${p} dl)
    target_include_directories(${n}_${p} PRIVATE "/home/ai/wangky/physics/D6Adapter/examples")
  endforeach()
endforeach()
''')
build=src/'bin'
inst=tree/'install'
provider=inst/'lib/libD6Build.so.2'
sp.run(['cmake','-S',src,'-B',build,'-DCMAKE_PREFIX_PATH='+str(inst),'-DCMAKE_BUILD_TYPE=Release'],check=True)
sp.run(['cmake','--build',build,'-j8'],check=True)
data={}
for n in cases:
    for p in ['float','double']:
        k=n+'_'+p
        z=sp.run([build/k,provider,out/(k+'.csv')],text=True,capture_output=True)
        print(k,z.returncode,z.stdout,z.stderr,flush=True)
        data[k]=dict(rc=z.returncode,output=z.stdout.strip(),error=z.stderr.strip())
(out/'results.json').write_text(json.dumps(data,indent=2)+'\n')
assert all(z['rc']==0 and 'PASS' in z['output'] for z in data.values())
