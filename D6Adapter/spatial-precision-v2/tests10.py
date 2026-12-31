"""512-step independent trajectory validation in both installed hosts."""
import csv,sys,json,subprocess as sp
from pathlib import Path
if not __debug__:raise RuntimeError("assertions required")
w,r=map(lambda x:Path(x).resolve(),sys.argv[1:3])
tree=w/'final'
tag=sys.argv[3] if len(sys.argv)>3 else 'diagnostics'
out=r/tag
src=w/tag
src.mkdir();out.mkdir()
cases=['fp10state','fp10reference']
for n in cases:
    f=n+'.cpp'
    (src/f).write_bytes((Path(__file__).resolve().parent/f).read_bytes())
(src/'CMakeLists.txt').write_text('''cmake_minimum_required(VERSION 3.21)
project(Workers LANGUAGES CXX)
find_package(D6Construction 2 CONFIG REQUIRED)
foreach(p float double)
  foreach(n '''+' '.join(cases)+''')
    if(p STREQUAL "float" AND n STREQUAL "fp10reference")
      continue()
    endif()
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
        if n=='fp10reference' and p=='float':continue
        k=n+'_'+p
        z=sp.run([build/k,provider,out/(k+'.csv')]+([src/('archive'+p)] if n=='fp10state' else []),text=True,capture_output=True)
        print(k,z.returncode,z.stdout,z.stderr,flush=True)
        data[k]=dict(rc=z.returncode,output=z.stdout.strip(),error=z.stderr.strip())
(out/'results.json').write_text(json.dumps(data,indent=2)+'\n')
assert all(z['rc']==0 for z in data.values())
