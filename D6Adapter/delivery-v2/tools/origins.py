"""Counterfactual checks. Instrument ONLY copies of the two source files.
Use the original link recipes with separate outputs, never edit installed products."""
from pathlib import Path
import sys,os,json,hashlib,shlex,csv,subprocess as sp,shutil,difflib
W,U,D,R=map(Path,sys.argv[1:])
A=W.parents[1];P=A.parent
D.mkdir();R.mkdir()
S=U/'sdk';F=W/'tree/mapping/base'
log=(R/'commands.log').open('x')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def run(cmd,cwd):
    print(str(cwd),shlex.join(list(map(str,cmd))),file=log,flush=True)
    sp.run(cmd,cwd=cwd,check=True)
def write(path,entries):
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,list(entries[0]));w.writeheader();w.writerows(entries)
def link(recipe,exe,subs,extra=None):
    cmd=shlex.split(recipe.read_text())
    cmd[cmd.index('-o')+1]=str(exe)
    cmd=[subs.get(x,x) for x in cmd if not x.startswith(('-Wl,--dependency-file=','-Wl,-Map,'))]
    if extra:cmd.insert(cmd.index('-o'),extra)
    run(cmd,recipe.parents[2])
def edit(p,token,repl):
    s=p.read_bytes().replace(b'\r',b'').decode()
    assert s.count(token)==1,token
    t=s.replace(token,repl)
    (D/p.name).write_text(t)
    with (R/'diagnostics.patch').open('a') as z:z.writelines(difflib.unified_diff(s.splitlines(True),t.splitlines(True),'a/'+p.name,'b/'+p.name))
    return D/p.name
def instrument(p,sig,tag,halt):
    return edit(p,sig,sig+'\n    {std::fputs("AUDIT_'+tag+'\\n",stderr); if(std::getenv("BLOCK_'+tag+'")){'+halt+'}}\n')
ext=P/'D6/bullet/PhysX D6/PhysXD6DrivePrep.cpp'
native=P/'bullet_p/src/BulletDynamics/ConstraintSolver/btPhysXD6Constraint.cpp'
before=[sha(ext),sha(native)]
ec=instrument(ext,'bool prepareD6Drive(const D6Drive& p,const PxTransform& b0,const PxTransform& b1,D6DriveRows& output)\n{','EXTERNAL','return false;')
nc=instrument(native,'void btPhysXD6Constraint::buildRows(const btTransform& a,const btTransform& b,btPhysXTgsJointRows& output) const\n{','BUILTIN','return;')
fixture=edit(S/'client/routes.cpp','d.desc.axis[0].motion=D6_LOCKED;','d.desc.axis[0].drive={0,128,8,0,1};d.desc.axis[0].target_velocity=.15625f;')
cc=json.loads((W/'tree/compile_commands.json').read_text())
roots=['PhysXJointPrep','PhysXHardPrep','PhysXLimitPrep','PhysXLinear3Prep','PhysXD6LockPrep','PhysXD6LimitPrep','PhysXD6DrivePrep']
proof=[]
binaries={}
for n in roots:
    q,=[x for x in cc if Path(x['file']).stem==n and 'D6Build.dir' in x['command']]
    assert Path(q['file'])==ext.parent/(n+'.cpp')
    cmd=shlex.split(q['command']);idx=cmd.index('-o')+1
    obj=cmd[idx]
    assert (F/obj).is_file() and obj in (F/'CMakeFiles/D6Build.dir/link.txt').read_text()
    assert n+'.cpp.o' in (F/'plugin.map').read_text()
    proof.append(dict(source=q['file'],source_sha=sha(Path(q['file'])),object=obj,object_sha=sha(F/obj)))
    if n==ext.stem:
        cmd[idx]=str(D/'provider.o');cmd[cmd.index(q['file'])]=ec
        opts=['-include','cstdio','-include','cstdlib']
        run(cmd+opts,F);binaries={obj:D/'provider.o'}
write(R/'sources.csv',proof)
link(F/'CMakeFiles/D6Build.dir/link.txt',D/'counter.so',binaries)
# Exercise the original worker in a separate directory, including its paired original archive.
O=W/'batch';worker=D/'worker'
shutil.copytree(S/'batch/install/lib',worker,symlinks=True)
exe=worker/'d6-original-fp32'
assert not exe.is_symlink()
f=A/'build/step01-20261215-122702-3tByYx/d6/bridge'
flags=(f/'CMakeFiles/PhysXPrepBridge.dir/flags.make').read_text()
fl=sum([shlex.split(line.split('=',1)[1]) for line in flags.splitlines() if line.startswith('CXX_')],[])
run(['c++',*fl,*opts,'-c',ec,'-o',D/'worker.o'],D)
link(O/'CMakeFiles/engine.dir/link.txt',exe,{},D/'worker.o')
blockedWorker=D/'worker-reject'
shutil.copytree(worker,blockedWorker,symlinks=True)
blockedSrc=D/'reject.cpp'
blockedSrc.write_text(ec.read_text().replace('std::getenv("BLOCK_EXTERNAL")','true'))
run(['c++',*fl,*opts,'-c',blockedSrc,'-o',D/'reject.o'],D)
link(O/'CMakeFiles/engine.dir/link.txt',blockedWorker/'d6-original-fp32',{},D/'reject.o')
results=[]
def test(cmd,block,expected,precision,route,policy,workerMode=False):
    env=dict(os.environ)
    for v in ['LD_LIBRARY_PATH','BLOCK_EXTERNAL','BLOCK_BUILTIN']:env.pop(v,None)
    if workerMode:env['LD_LIBRARY_PATH']=str(blockedWorker if block else worker)
    if block:env['BLOCK_'+block]='1'
    p=sp.run(cmd,cwd=D,capture_output=True,text=True,env=env,timeout=35)
    x=p.stderr.count('AUDIT_EXTERNAL\n');b=p.stderr.count('AUDIT_BUILTIN\n')
    message=p.stderr.replace('AUDIT_EXTERNAL\n','').replace('AUDIT_BUILTIN\n','').strip()
    row=dict(precision=precision,route=route,policy=policy,blocked=block or 'none',rc=p.returncode,external=x,builtin=b,detail=message[:320],signature=','.join(p.stdout.split(',')[:11]) if not workerMode else p.stdout.strip())
    results.append(row);write(R/'calls.csv',results)
    print(json.dumps(row),flush=True)
    assert p.returncode in (0,1) and (p.returncode==0)==expected
    if policy:assert x>0 and not b
    else:assert b>0 and not x
    if not expected and policy:assert ('failed (' in message if workerMode else 'code ' in message or 'rc=' in message)
    return row['signature']
for block in [None,'EXTERNAL']:
    test([U/'clients/tree/drive',(blockedWorker if block else worker)/'libD6Prep.so.1.0.0'],block,block is None,'float','original',1,True)
for profile in ['tree','public2']:
 for p in ['float','double']:
    B=U/'clients'/profile
    target='routes_'+p
    q,=[x for x in json.loads((B/'compile_commands.json').read_text()) if ('/'+target+'.dir/') in x['command']]
    cmd=shlex.split(q['command']);idx=cmd.index('-o')+1
    co=D/(target+'.o');prev=cmd[idx]
    cmd[idx]=co;cmd[cmd.index(q['file'])]=fixture
    run(cmd,B)
    nativeObj=D/('native-'+p+'.o')
    cmd[idx]=nativeObj;cmd[cmd.index(fixture)]=nc
    run(cmd+opts+['-iquote',native.parent],B)
    out=D/(profile+'-'+target)
    link(B/('CMakeFiles/'+target+'.dir/link.txt'),out,{prev:co},nativeObj)
    for ix,r in enumerate(['1','2','3A','3B'],1):
        for policy in [0,1]:
            args=[out,D/'counter.so',str(ix),str(policy),'1']
            ref=test(args,None,True,profile+'-'+p,r,policy)
            assert test(args,'BUILTIN' if policy else 'EXTERNAL',True,profile+'-'+p,r,policy)==ref
            test(args,'EXTERNAL' if policy else 'BUILTIN',False,profile+'-'+p,r,policy)
assert len(results)==98 and before==[sha(ext),sha(native)]
(R/'summary.json').write_text(json.dumps(dict(entries=len(results),units=7,profiles=2,precisions=2,paired_cases=16,external_errors=17,source_intact=True),indent=2)+'\n')
