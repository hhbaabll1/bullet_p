"""Read-only second orientation measurement. Original, unmodified host captures remain authoritative."""
from pathlib import Path
import os,sys,csv,hashlib,subprocess as sp,json
if not __debug__:raise SystemExit('assertions required')
A,W,R=[Path(os.environ[k]) for k in ('A','W','R')]
sys.path.insert(0,str(A/'response-v2'))
import fp5matrix
m,_=fp5matrix.helpers()
sdk=W/'release/install'
tmp=W/'orientation'
tmp.mkdir()
src=m.B/'pressure/source/matrix.cpp'
inputs={src:json.loads((m.L/'inputs.json').read_text())[str(src)]}
m.verify(inputs)
d={'__name__':'orientation_driver'}
exec(compile((W/'island32-source32.py').read_text(),'<island grid>','exec'),d)
x=d['prepare_client'](src.read_text())
x='extern "C" void d6rhsGetRotation(const double*,float*);\n'+x
needle='for(auto& b:bodies)r.state(b->getCenterOfMassPosition(),b->getLinearVelocity(),b->getAngularVelocity(),b->getOrientation());'
assert x.count(needle)==1
x=x.replace(needle,needle+r'''
            static FILE* extra=std::fopen(std::getenv("BASIS32"),"wb");
            REQUIRE_FP(extra);
            for(auto& b:bodies){
                double basis[9];float q[4];
                const auto& mat=b->getCenterOfMassTransform().getBasis();
                for(int i=0;i<3;++i)for(int k=0;k<3;++k)basis[3*i+k]=mat[i][k];
                d6rhsGetRotation(basis,q);
                REQUIRE_FP(std::fwrite(q,sizeof(float),4,extra)==4);
            }
''')
client=tmp/'second.cpp'
client.write_text(x)
def run(cmd):
    cmd=list(map(str,cmd))
    if '-c' in cmd:cmd[cmd.index(str(src))]=str(client)
    sp.run(cmd,check=True,cwd=tmp)
app=m.build(sdk,tmp,run,'double',inputs)
target=tmp/'raw.bin';extra=tmp/'record.bin'
cases=list(csv.DictReader((R/'island32/source32-grid/trials.csv').open()))
with (R/'orientation.csv').open('x') as f:
    w=csv.writer(f)
    w.writerow(['index','bodies','frames','same_host_trace','raw_quat_unequal','same_readout_unequal'])
    for c in cases:
        i=int(c['index']);n=int(c['joints'])
        par=[str(n),str(int(c['topology']=='chain')),str(int(c['preprocessing']=='improved-slerp')),c['scaled'],str(m.MODES.index(c['mode'])),'1']
        sp.run([app,'0',sdk/'lib/libD6Build.so.2','-',*par,target],cwd=tmp,check=True,capture_output=True,env=dict(os.environ,D6W_LOG=str(tmp/'seeds.csv'),BASIS32=str(extra)))
        data=target.read_bytes()
        assert hashlib.sha256(data).hexdigest()==c['native_sha']
        a=memoryview((R/'raw'/('reference'+str(i)+'.bin')).read_bytes()).cast('d')
        b=memoryview(data).cast('d')
        z=memoryview(extra.read_bytes()).cast('f')
        assert len(z)==40*(n+1)*4
        raw=projection=0
        for frame in range(40):
            for j in range(n+1):
                k=frame*(25*n+13)+13*j+9
                h=(frame*(n+1)+j)*4
                raw+=sum(a[k+t]!=b[k+t] for t in range(4))
                projection+=sum(a[k+t]!=z[h+t] for t in range(4))
        w.writerow([i,n+1,40,1,raw,projection])
m.verify(inputs)
print('Secondary rotation readout completed')
