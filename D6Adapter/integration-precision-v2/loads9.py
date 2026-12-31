"""Compare independent native FP32 SI and the double-host SOURCE32 motion path."""
import csv,sys,json,subprocess as sp
from pathlib import Path
if not __debug__:raise RuntimeError("assertions required")
w,r=map(lambda x:Path(x).resolve(),sys.argv[1:3])
tree=w/'final'
tag=sys.argv[3] if len(sys.argv)>3 else 'loads'
out=r/tag
src=w/tag
src.mkdir();out.mkdir()
(src/'loads.cpp').write_bytes((Path(__file__).resolve().parent/'fp9loads.cpp').read_bytes())
cases=['loads']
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

def read(p):
    with (out/('loads_'+p+'.csv')).open() as f:return list(csv.reader(f))
a,b=read('float'),read('double')
assert len(a)==64 and len(b)==192
for x,y in zip(a,b):
    assert x[:3]==y[:3] and len(x)==len(y)==21
    for k in range(3,21):
        assert float(x[k])==float(y[k]),(x[:3],k,x[k],y[k])
print('FP9 CROSS-WIDTH PASS cases=64 fields=1152')
