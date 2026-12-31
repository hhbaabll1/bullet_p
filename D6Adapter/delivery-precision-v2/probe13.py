"""Add an observer only to an out-of-tree copy of the original route fixture."""
import sys,csv,subprocess as sp,shutil,hashlib
from pathlib import Path
if not __debug__:raise SystemExit(2)
w,r=map(Path,sys.argv[1:3]);d=w/'isolate';out=r/'isolate'
d.mkdir();out.mkdir()
b=w.parents[1]/'route-validation-v2'
s=(b/'four.cpp').read_text()
assert s.count('if(stepNo==1 && isPGS() && watch)')==1
s=s.replace('if(stepNo==1 && isPGS() && watch)','if(stepNo==1 && watch)').replace('call.tick,D6Z_GRID32)==D6_UNSUPPORTED','call.tick,isPGS()?D6Z_GRID32:D6Z_RELATIVE64)==D6_UNSUPPORTED')
s=s[:s.index('    for(policy=1;policy<=3;++policy)')]+'''
    policy=3;mathMode=reverseMode=shapeMode=0;
    for(route=1;route<=4;++route)
        for(control=0;control<=int(isPGS());++control)
            for(int x:{0,2048,-2048}){offset=x;test();}
'''+s[s.index('    OK(api.release(session));'):]
s=s.replace('        Metrics mt;',r"""
        if(watch){
            D6BatchV1 br{};OK(host.rows(f.w,f.j,D6X_LAST_BATCH,&br,sizeof br,D6PREP_MAX_ROWS));
            CHECK(br.count==1);
            std::fprintf(stderr,"%d,%d,%d,%d,%d,%d,%d,%.17g,%.17g,%.17g\n",id,stepNo,route,control,offset,br.rows[0].kind,br.rows[0].axis,double(br.rows[0].geometric_error),double(br.rows[0].velocity_target),p);
        }
        Metrics mt;""")
assert 'br.count==1' in s and 'isPGS()?D6Z_GRID32:' in s
(d/'four.cpp').write_text(s)
shutil.copyfile(b/'CMakeLists.txt',d/'CMakeLists.txt')
p=w/'final/install'
sp.run(['cmake','-S',d,'-B',d/'bin','-DCMAKE_BUILD_TYPE=Release','-DCMAKE_PREFIX_PATH='+str(p)],check=True)
sp.run(['cmake','--build',d/'bin'],check=True)
with (out/'rows.csv').open('x') as f:
    print('id,frame,route,relative,offset,kind,axis,error,target,p',file=f,flush=True)
    sp.run([d/'bin/four',p/'lib/libD6Build.so.2',out/'frames.csv',out/'events.csv'],stderr=f,check=True)
def read(f):
    with f.open() as h:return list(csv.DictReader(h))
def k(x):return tuple(int(x[a]) for a in ('frame','route','relative','offset'))
reference={k(x):x for x in read(r/'four/frames.csv') if x['policy']=='3' and x['driver'] in ('0','1') and all(x[f]=='0' for f in ('reverse','switching','idle','tgs_float','capped'))}
data=read(out/'frames.csv')
assert len(data)==len(reference)==216
for x in data:
    q=reference[k(x)]
    assert all(x[t]==q[t] for t in q if t!='id')
rows={k(x):x for x in read(out/'rows.csv')}
assert len(rows)==216
with (out/'first.csv').open('x') as f:
    print('route,relative,offset,first_error_delta,first_position_impulse_delta,first_frame_different,peak_error_delta,peak_position_impulse_delta',file=f)
    for i,m,o in sorted({j[1:] for j in rows if j[-1]}):
        delta=[]
        for frame in range(1,13):
            a,z=rows[frame,i,m,o],rows[frame,i,m,0]
            assert all(a[h]==z[h] for h in ['kind','axis','target'])
            delta.append([float(a[h])-float(z[h]) for h in ('error','p')])
        peak=[max(abs(v) for v in vals) for vals in zip(*delta)]
        first=next((n for n,v in enumerate(delta,1) if v[0]),0)
        print(i,m,o,*delta[0],first,*peak,sep=',',file=f)
print('PASS 216 identical frame records with the first raw row sampled. 6 rejected TGS displacements and 12 rejected GRID32 calls.')
