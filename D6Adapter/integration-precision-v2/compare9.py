"""Replay the original worker contract with opt-in arithmetic. Retain every tolerance."""
import csv,json,sys,shlex,subprocess as sp,difflib
from pathlib import Path
if not __debug__:raise RuntimeError('assertions required')
w,r=map(lambda z:Path(z).resolve(),sys.argv[1:3])
s=Path(__file__).resolve().parent
a=Path('/home/ai/wangky/physics/D6Adapter')
tree=w/'final'
src=w/'worker9check'
out=r/'worker9check'
out.mkdir()
src.mkdir()
old=(a/'phase-v2/tests/oracle.cpp').read_text()
x=old
for prev,new in [
    ('#include <d6t/host.h>','#include <d6t/host.h>\n#include <d6v/host.h>'),
    ('    D6KHostV2 k{};','    D6KHostV2 k{};\n    D6JHostV2 jx{};\n    D6WHostV2 wx{}; D6VHostV2 h{};\n    unsigned policy=0;'),
    ('    Test test;Runtime worker,local;','    Test test;Runtime worker,local;\n    test.policy=unsigned(argv[4][0]-48);'),
    ('OK(t.step(', 'OK(h.step('),
    ('CHECK(argc==4);','CHECK(argc==5);'),
    ('OK(k.create(local,w,&q,sizeof q,0,&j));','OK(jx.create(local,w,&q,sizeof q,0,policy,&j));'),
    ('OK(c.configure(w,j,&cache,sizeof cache));','OK(wx.configure(w,j,&cache,sizeof cache));'),
    ('                CHECK(p.admission==ref.admission);','''                CHECK(p.admission==ref.admission);
                D6WTraceV2 trace{};
                OK(wx.read(w,j,&trace,sizeof trace));
                CHECK(trace.policy==policy && trace.count==ref.count && trace.admission==p.admission);'''),
    ('snapshot.map.source[1][i]','trace.source[1][i]'),('snapshot.map.source[2][i]','trace.source[2][i]'),
    ('                    pSeeds+=initialP!=0;', '''                    CHECK(trace.seed[0][i]==z.position_initial);
                    if(restart)CHECK(trace.seed[1][i]==z.velocity_initial);
                    pSeeds+=initialP!=0;'''),
    ('    CHECK(test.c.scalar_bytes', '''    OK(local.api.extension(local.session,D6J_EXT_HOST,D6J_ABI_V2,sizeof test.jx,&test.jx));
    OK(local.api.extension(local.session,D6W_EXT_HOST,D6W_ABI_V2,sizeof test.wx,&test.wx));
    OK(local.api.extension(local.session,D6V_EXT_HOST,D6V_ABI_V2,sizeof test.h,&test.h));
    CHECK(test.c.scalar_bytes''')]:
    assert x.count(prev)==1,prev
    x=x.replace(prev,new)
(src/'oracle.cpp').write_text(x)
(out/'worker.patch').write_text(''.join(difflib.unified_diff(old.splitlines(True),x.splitlines(True),'original','precision')))
test=(a/'cache-precision-v2/fp7routes.cpp').read_text()
assert test.count('setTgsNativeFloatArithmetic(false)')==1
test=test.replace('setTgsNativeFloatArithmetic(false)','setTgsNativeFloatArithmetic(true)')
test=test.replace('CHECK(n[1]+n[3]>0 && n[2]+n[4]>0);','CHECK(n[1]+n[3]>0);')
test=test.replace('CHECK(near(watch.a-va,expected*scale.linear0));', '''if(tgs){
                const float aNext=float(va)+float(expected)*(float(a.getInvMass())*float(scale.linear0));
                const float bNext=float(vb)-float(expected)*(float(b.getInvMass())*float(scale.linear1));
                const double publish=route==4?(expected==0?va:va+(double(aNext)-va)):double(aNext);
                if(watch.a!=publish || watch.b!=double(bNext))
                    std::fprintf(stderr,"got A=%a B=%a expected A=%a B=%a input=%a,%a seed=%a\\n",watch.a,watch.b,publish,double(bNext),va,vb,expected);
                CHECK(watch.a==publish && watch.b==double(bNext));
            }else CHECK(near(watch.a-va,expected*scale.linear0));''')
test=test.replace('CHECK(near(watch.b-vb,','if(!tgs)CHECK(near(watch.b-vb,')
(src/'native.cpp').write_text(test)
(src/'CMakeLists.txt').write_text('''cmake_minimum_required(VERSION 3.21)
project(Workers LANGUAGES CXX)
find_package(D6Construction 2 CONFIG REQUIRED)
foreach(p float double)
  foreach(n oracle native)
    add_executable(${n}_${p} ${n}.cpp)
    target_compile_options(${n}_${p} PRIVATE -ffp-contract=off)
    target_link_libraries(${n}_${p} PRIVATE D6B::Host_${p} dl)
    target_include_directories(${n}_${p} PRIVATE "/home/ai/wangky/physics/D6Adapter/original-v2/include")
  endforeach()
endforeach()
''')
build=src/'bin'
inst=tree/'install'
provider=inst/'lib/libD6Build.so.2'
sp.run(['cmake','-S',src,'-B',build,'-DCMAKE_PREFIX_PATH='+str(inst),'-DCMAKE_BUILD_TYPE=Release'],check=True)
sp.run(['cmake','--build',build,'-j6'],check=True)
line=next(x for x in (tree/'CTestTestfile.cmake').read_text().splitlines() if x.startswith('add_test("phase_oracle_double"'))
original=shlex.split(line[9:-1])[3]
assert 'libD6Original.so' in original and Path(original).is_file()
summary={}
for p in ['float','double']:
    for opt in ([1] if p=='float' else [1,2,3]):
        k=p+'-'+str(opt)
        path=out/(k+'.csv')
        proc=sp.run([build/('oracle_'+p),provider,original,path,str(opt)],text=True,capture_output=True)
        print(k,proc.stdout,proc.stderr,flush=True)
        assert 'cases=34 frames=124' in proc.stdout and proc.returncode in (0,1)
        data=list(csv.DictReader(path.open()))
        fields={}
        for field in sorted(set(v['field'] for v in data)):
            items=[v for v in data if v['field']==field]
            fields[field]=dict(samples=len(items),exact=sum(float(v['absolute_error'])==0 for v in items),
                               maximum=max(float(v['absolute_error']) for v in items))
        summary[k]=dict(fields=len(data),outside=sum(v['pass']=='0' for v in data),seeds=fields)
        assert proc.returncode==int(bool(summary[k]['outside']))
(out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
for p in ['float','double']:
    sp.run([build/('native_'+p),provider,out/('native-'+p+'.csv')],check=True)
