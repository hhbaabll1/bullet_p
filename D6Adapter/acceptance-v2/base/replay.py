"""From /home/ai/wangky/physics. No output directories in original trees."""
import os,sys,csv,platform,io,shlex,zipfile,re,json,hashlib,tempfile,time,resource,subprocess as sp,statistics,collections
from pathlib import Path
a='step01-20261215-122702-3tByYx'
b='step13-20261215-094250Z-verified'
A=Path.cwd()/'D6Adapter'
W=A/'build'/b
D=A/'build'/a
O=A/'results'/a
N=A/'results'/b/'numeric'
so=W/'install/prep/lib/libD6Prep.so.1.0.0'
def h(d):return hashlib.sha256(d).hexdigest()
def filehash(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
buf=io.BytesIO()
z=zipfile.ZipFile(buf,'w',zipfile.ZIP_DEFLATED,compresslevel=5)
info={'start':time.strftime('%FT%T%z'),'machine':platform.platform(),'load_start':os.getloadavg()}
def emit(k,o):z.writestr(k,json.dumps(o,sort_keys=True,indent=1,ensure_ascii=False)+'\n')
resource.setrlimit(resource.RLIMIT_CORE,(0,0))
runlog=[];hashes={}
def one(k,args,wd,timeout=135):
    exe=Path(args[0]); assert exe.is_relative_to(A/'build') and exe.is_file(),exe
    if str(exe) not in hashes:hashes[str(exe)]=filehash(exe)
    args=list(map(str,args))
    cmd=(['taskset','-c','2'] if k.startswith('performance/') else [])+args
    tic=time.monotonic()
    try:
        r=sp.run(cmd,cwd=wd,stdout=sp.PIPE,stderr=sp.PIPE,timeout=timeout)
        code=r.returncode;out=r.stdout;err=r.stderr
    except sp.TimeoutExpired as e:
        code=124;out=e.stdout or b'';err=e.stderr or b''
    runlog.append(dict(name=k,cmd=cmd,code=code,seconds=round(time.monotonic()-tic,6),stdout_sha=h(out),stderr_sha=h(err)))
    z.writestr(k+'.out',out)
    if err:z.writestr(k+'.err',err)
    return out
def rows(s):return list(csv.DictReader(io.StringIO(s.decode())))
def pc(s):
    return {tuple(v[x] for x in ['topology','joints','preprocessing','scaled','mode']):{k:w for k,w in v.items() if not k.endswith('_us')} for v in rows(s)}
with tempfile.TemporaryDirectory(prefix='d6-freeze-',dir='/dev/shm') as temp:
    wd=Path(temp)
    os.environ.update(HOME=temp,TMPDIR=temp,OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',LC_ALL='C.UTF-8',PYTHONDONTWRITEBYTECODE='1')
    reg=json.loads((O/'linux_all/registry.json').read_bytes())['tests']
    assert len(reg)==42
    for test in reg:
        assert Path(test['command'][0]).is_relative_to(D/'linux_all')
        one('original/'+test['name'],test['command'],wd)
    for precision in ['float','double']:
        p=W/precision;outdir=wd/precision;outdir.mkdir()
        defs=(p/'CTestTestfile.cmake').read_text()
        for line in defs.splitlines():
            if not line.startswith('add_test('):continue
            n,*arg=shlex.split(line[9:-1])
            args=[arg[0]]
            for val in arg[1:]:
                valp=Path(val)
                if valp.is_absolute() and valp.suffix!='.so' and valp!=so:
                    assert valp.parent==p and valp.name in {'phase-Gear','phase-Rack','checkpoint-data','runtime-data','limits','example.d6'},val
                    val=str(outdir/valp.name)
                args.append(val)
            one(precision+'/'+n,args,outdir)
    one('advanced/original_two_phase',[W/'original_two_phase'],wd)
    one('advanced/policy_oracle',[W/'policy_oracle',so],wd)
    compare={}
    for name,args,ref in [('sdk',[],'sdk.csv'),('sdk',['raw'],'sdk.rows'),('float-rows',[so],'float.rows'),('double-rows',[so],'double.rows'),('source',[],'source.csv'),('float',[so],'float.csv'),('double',[so],'double.csv')]:
        out=one('numeric/'+ref,[W/'numeric'/name]+args,wd)
        compare[ref]=[h(out),filehash(N/ref)]
    emit('numeric/byte-compare.json',compare)
    info['numeric_file_matches']=sum(x==y for x,y in compare.values())
    hashes[str(so)]=filehash(so)
    assert all(filehash(Path(path))==v for path,v in hashes.items())
    emit('binary-hashes.json',hashes);emit('commands.json',runlog)
    info['runs']={g:[sum(not c['code'] for c in runlog if c['name'].split('/')[0]==g),sum(c['name'].split('/')[0]==g for c in runlog)] for g in sorted(set(c['name'].split('/')[0] for c in runlog))}
    info['failures']=[x['name'] for x in runlog if x['code']]
    info['end']=time.strftime('%FT%T%z')
    info['load_end']=os.getloadavg()
    emit('summary.json',info)
z.close()
sys.stdout.buffer.write(buf.getvalue())
