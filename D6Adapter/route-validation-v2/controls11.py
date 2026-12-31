#!/usr/bin/env python3
"""Matched controls. Neither the primary 4+2 budget nor the original contact probes are overwritten."""
from pathlib import Path
import sys, csv, subprocess as sp, shutil, hashlib
if not __debug__:raise RuntimeError("requires assertions")
w,r=[Path(s).resolve(strict=True) for s in sys.argv[1:]]
base=Path('/home/ai/wangky/physics/D6Adapter')
sdk=w/'final/install'
src=w/'controls'
out=r/'controls'
src.mkdir()
out.mkdir()
for n in ['routing.cpp','world_fixture.hpp']:
    shutil.copy2(w/'fixtures'/n,src/n)
loaded=(base/'acceptance-v2/boundary/loaded.cpp').read_text()
pin='OK(api.extension(session,D6K_EXT_HOST'
routing=(src/'routing.cpp').read_text()
extra=routing[routing.index('OK(api.extension(session,D6J_EXT_HOST'):routing.index(pin)]
assert loaded.count(pin)==1 and 'fp11Spatial.scalar_bytes==8' in extra
(src/'loaded.cpp').write_text(loaded.replace(pin,extra+pin))
cm=(w/'fixtures/CMakeLists.txt').read_text()
lines=cm.splitlines()
l,=[l for l in lines if 'foreach(scene ' in l]
cm=cm.replace(l,'  foreach(scene loaded)')
old=(Path(__file__).resolve().parent/'four.cpp').read_text()
old=old[:old.index('    for(policy=1;policy<=3;++policy)')]+"""
    policy=D6J_HOST64;mathMode=0;offset=0;
    for(route=1;route<=3;route+=2)for(control=0;control<=5;++control)
        for(reverseMode=0;reverseMode<=1;++reverseMode)for(shapeMode=0;shapeMode<=1;++shapeMode)test();
"""+old[old.index('    OK(api.release(session));'):]
mark='unsigned o=unsigned(r.key.owner)-1;'
assert old.count(mark)==1 and old.count('P=4,V=2')==1
old=old.replace(mark,mark+"""
            if(si && e.kind==BT_HOOK_BEFORE && e.phase==BT_HOOK_POSITION && e.iteration==0 && stepNo==1 && i==0)
                std::printf("batch_first,%d,%d,%d,%d,%d,%u\\n",id,route,control,reverseMode,shapeMode,o+1);""")
for p in (4,16):
    (src/f'order{p}.cpp').write_text(old.replace('P=4,V=2',f'P={p},V={p//2}'))
    cm+=f"""
add_executable(order{p} order{p}.cpp)
target_compile_features(order{p} PRIVATE cxx_std_17)
target_compile_options(order{p} PRIVATE -ffp-contract=off)
target_link_libraries(order{p} PRIVATE D6B::Host_double dl)
"""
(src/'CMakeLists.txt').write_text(cm)
def run(cmd,file):
    with (out/file).open('w') as f:sp.run(list(map(str,cmd)),cwd=src,check=True,stdout=f,stderr=sp.STDOUT)
run(['cmake','-S','.', '-B','bin','-DCMAKE_BUILD_TYPE=Release','-DCMAKE_PREFIX_PATH='+str(sdk)],'configure.log')
run(['cmake','--build','bin','--parallel','4'],'build.log')
lib=sdk/'lib/libD6Build.so.2'
for mode in ('host64','mixed64'):
    run(['bin/loaded_'+mode,lib,out/(mode+'.csv')],mode+'.log')
def read(f):
    with f.open() as h:return list(csv.DictReader(h))
stats=[]
for mode in ('host64','mixed64'):
    data=read(out/(mode+'.csv'))
    m={(v['id'],v['route'],v['native'],int(v['option'])):v for v in data}
    assert len(m)==48 and all(v['status']=='0' for v in m.values())
    for (i,n,native,opt),x in m.items():
        if opt==0:continue
        ref=1 if i=='F07' and opt>1 else 0
        y=m[i,n,native,ref]
        gap=max(abs(float(x[k])-float(y[k])) for k in 'vx vy vz wx wy wz'.split())
        dt=abs(float(x['tangent'])-float(y['tangent']))
        if i=='F06' and opt==3:assert gap>0 and dt>1e-4
        stats.append([mode,i,n,native,opt,ref,gap,dt])
with (out/'boundary.csv').open('w',newline='') as h:
    wr=csv.writer(h)
    wr.writerow('policy id route native option ref max_motion_delta tangent_delta'.split())
    wr.writerows(stats)
print('binding probes',len(stats),'unchanged',sum(line[-2]==0 for line in stats))
def key(x):
    return tuple(int(x[k]) for k in 'route driver capped reverse frame'.split())
def gap(a,b,keys):
    return max(abs(float(a[k])-float(b[k])) for k in keys.split())
baseline={key(x):x for x in read(r/'four/frames.csv') if all(int(x[k])==0 for k in ('tgs_float','idle','switching','offset')) and x['policy']=='3' and x['route'] in ['1','3']}
assert len(baseline)==576
with (out/'orders.csv').open('w',newline='') as h:
    wr=csv.writer(h)
    wr.writerow('position velocity route driver capped frame first reverse_first dx dv di dfdt'.split())
    for p in (4,16):
        file=f'order{p}'
        run(['bin/'+file,lib,out/(file+'.csv'),out/(file+'.events.csv')],file+'.log')
        records=[line.split(',') for line in (out/(file+'.log')).read_text().splitlines() if line.startswith('batch_first,')]
        byid={line[1]:int(line[-1]) for line in records}
        assert len(byid)==len(records)==48
        samples={key(x):x for x in read(out/(file+'.csv'))}
        assert samples.keys()==baseline.keys()
        if p==4:
            for k,v in samples.items():
                assert all(v[j]==baseline[k][j] for j in v if j!='id')
        for (n,c,cap,rev,frame),x in samples.items():
            if rev:continue
            y=samples[n,c,cap,1,frame]
            wr.writerow([p,p//2,n,c,cap,frame,byid[x['id']],byid[y['id']],
                *[gap(x,y,z) for z in ('a b c','va vb vc','total_p total_v','external point fixed')]])
for p in sorted(src.glob('*')):
    if p.is_file():shutil.copy2(p,out/p.name)
print('controls complete')
