"""Pair the exact installed SDK with a private rebuild of two solver units."""
import os,sys,subprocess as sp,shlex,json,hashlib,difflib,concurrent.futures,shutil
from pathlib import Path
import generate
assert __debug__
S=Path(__file__).resolve().parent
A=S.parent
L=A/'build/d6-recovery-step18-20261221-01'
T=A/'build/d6-fp64-step13-20261221-01/final'
B=A.parent/'bullet_p/src/BulletDynamics'
kind=sys.argv[1]
assert kind in ('release','san','trace')
W=Path(os.environ['J'])/kind
R=Path(os.environ['O'])/('build-'+kind)
for path,root in [(W,A/'build'),(R,A/'results')]:
    assert path.resolve()==path and path.is_relative_to(root)
    assert path.relative_to(root).parts[0].startswith('d6-host-cost-step21-')
    assert path.parent.name in ('current','final')
for f in W,R:f.mkdir(exist_ok=True)
I=W/'install'
base=L/('san' if kind=='san' else 'release')
if not I.exists():shutil.copytree(base/'install',I,symlinks=True)
def sha(b):return hashlib.sha256(b).hexdigest()
def raw(lib,name):return sp.check_output(['ar','p',lib,name])
def members(lib):return sp.check_output(['ar','t',lib],text=True).splitlines()
diff=[];entries=[];files={}
for name,func in [('ConstraintSolver/btSequentialImpulseConstraintSolver.cpp',generate.si),('Dynamics/btPhysXTgsDynamicsWorld.cpp',generate.world)]:
    ref=T/'overlay/src/BulletDynamics'/name
    src=ref if func==generate.si else L/'release'/ref.name
    upstream=B/name
    content=func(src.read_text(),upstream.read_text())
    obj=ref.name+'.o'
    files[obj]=ref
    (W/ref.name).write_text(content)
    entries.append([str(src),sha(src.read_bytes()),str(upstream),sha(upstream.read_bytes()),sha(content.encode())])
    diff.extend(difflib.unified_diff(src.read_text().splitlines(True),content.splitlines(True),'before/'+ref.name,'after/'+ref.name))
(R/'host.patch').write_text(''.join(diff))
(R/'sources.json').write_text(json.dumps(entries,indent=2))
commands=json.loads((T/'compile_commands.json').read_text())
def compile_one(p,obj):
    ref=files[obj];d=W/p;d.mkdir(exist_ok=True)
    old=L/'release/install/host/lib'/p/'libBulletDynamics.a'
    proof=(T/'CMakeFiles'/('extension_'+p+'.dir')/'overlay/src/BulletDynamics/ConstraintSolver'/obj if 'Sequential' in obj else L/'release'/p/obj)
    assert raw(old,obj)==proof.read_bytes()
    cc,=[shlex.split(x['command']) for x in commands if x['file']==str(ref) and ('-DBT_USE_DOUBLE_PRECISION' in x['command'])==(p=='double')]
    cc=cc[:cc.index('-o')]+['-I'+str(q) for q in [S,A/'recovery-boundary-v2',A/'special-contact-v2',I/'include',ref.parent]]
    if 'Sequential' not in obj:cc+=['-std=c++17','-DD6_HOST_BYTES='+('8' if p=='double' else '4')]
    if kind=='san':cc+=['-O1','-g1','-fsanitize=address,undefined','-fno-sanitize-recover=all','-fno-omit-frame-pointer']
    if kind=='trace':cc+=['-DD6HC_INSTRUMENT']
    cc+=['-fmax-errors=4','-o',str(d/obj),'-c',str(W/ref.name)]
    key=sha((W/ref.name).read_bytes()+(S/'providers.hpp').read_bytes()+(S/'plain_joints.hpp').read_bytes()+str(cc).encode())
    keyfile=d/(obj+'.key')
    (R/(p+'-'+obj+'.cmd')).write_text(shlex.join(cc)+'\n')
    if not (d/obj).exists() or not keyfile.exists() or keyfile.read_text()!=key:
        sp.run(cc,check=True);keyfile.write_text(key)
with concurrent.futures.ThreadPoolExecutor(4 if kind!='san' else 2) as pool:
    jobs=[pool.submit(compile_one,p,obj) for p in ('float','double') for obj in files]
    for task in jobs:task.result()
for p in ('float','double'):
    lib=I/'host/lib'/p/'libBulletDynamics.a'
    before=base/'install'/lib.relative_to(I)
    assert members(before)==members(lib)
    assert all(members(lib).count(obj)==1 for obj in files)
    work=lib.with_suffix('.next')
    shutil.copyfile(before,work)
    sp.run(['ar','rcs',work,*[W/p/k for k in files]],check=True)
    assert members(before)==members(work)
    assert all(raw(work,k)==(W/p/k).read_bytes() for k in files)
    work.replace(lib)
    print(p,kind,'replaced',len(files),'of',len(members(lib)),sha(lib.read_bytes()),flush=True)
