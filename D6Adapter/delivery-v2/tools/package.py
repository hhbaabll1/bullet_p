"""Produce an SDK from exactly the freshly installed trees. All rewrites are inside staging."""
from pathlib import Path
import sys,os,csv,hashlib,shutil,subprocess as sp,difflib,json,platform
W,R=map(Path,sys.argv[1:3])
S=Path(__file__).resolve().parent.parent
A=W.parents[1]
P=A.parent
root=W/('stage-'+R.name)/'sdk'
R.mkdir()
root.mkdir(parents=True)
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def copy(a,b):
    b.parent.mkdir(exist_ok=True,parents=True)
    shutil.copy2(a,b)
    assert sha(a)==sha(b)
diff=[]
for n in ['tree','public2','batch']:
    f=W/n/'install'
    receipt=W.parent.parent/'results'/W.name/('host' if n=='tree' else n)/'install.sha256'
    sp.run(['sha256sum','--quiet','-c',receipt],cwd=f,check=True)
    shutil.copytree(f,root/n/'install',symlinks=True)
    if n=='batch':continue
    cfg=root/n/'install/lib/cmake/D6Construction/D6ConstructionConfig.cmake'
    old=cfg.read_text()
    target='set(D6B_HOST_ROOT "/home/ai/wangky/physics/bullet_p")'
    assert old.count(target)==1
    new=old.replace(target,'get_filename_component(D6B_HOST_ROOT "${_prefix_d6b}/../../deps" ABSOLUTE)')
    diff.extend(difflib.unified_diff(old.splitlines(True),new.splitlines(True),'a/'+str(cfg.relative_to(root)),'b/'+str(cfg.relative_to(root))))
    cfg.write_text(new)
(R/'relocation.patch').write_text(''.join(diff))
for p in (P/'bullet_p/src').rglob('*'):
    if p.is_file() and p.suffix in ['.inl','.h','.hpp','.inc','.tpp']:
        assert not p.is_symlink()
        copy(p,root/'deps'/p.relative_to(P/'bullet_p'))
for precision in ('float','double'):
    for lib in ('LinearMath','BulletCollision'):
        path=Path('build/native-complex-20261215')/precision/'src'/lib/('lib'+lib+'.a')
        copy(P/'bullet_p'/path,root/'deps'/path)
copy(P/'bullet_p/LICENSE.txt',root/'licenses/bullet_p.txt')
for name in ('NVIDIA-LICENSE.txt','BULLET-LICENSE.txt'):
    copy(P/'D6/bullet/PhysX D6'/name,root/'licenses'/name)
copy(P/'D6/bullet/bullet3-master/LICENSE.txt',root/'licenses/bridge-bullet.txt')
shutil.copytree(S/'client',root/'client')
copy(S/'client/README.md',root/'README.md')
copy(S/'tools/consume.sh',root/'verify.sh')
(root/'verify.sh').chmod(0o755)
links={}
files=[]
for p in sorted(root.rglob('*')):
    n=str(p.relative_to(root))
    if p.is_symlink():
        assert not Path(os.readlink(p)).is_absolute() and p.resolve(strict=True).is_relative_to(root)
        links[n]=os.readlink(p)
    elif p.is_file():
        if p.suffix in ('.cmake','.h','.hpp','.inl','.c','.cpp') or p.name=='CMakeLists.txt':
            assert b'/home/ai/wangky/physics/' not in p.read_bytes(),n
        files.append([n,p.stat().st_size,sha(p)])
(root/'LINKS.json').write_text(json.dumps(links,indent=2)+'\n')
(root/'SHA256SUMS').write_text(''.join(h+'  '+n+'\n' for n,size,h in files)+sha(root/'LINKS.json')+'  LINKS.json\n')
with (R/'files.csv').open('x') as f:
    w=csv.writer(f);w.writerow(['path','bytes','sha256']);w.writerows(files)
with (R/'environment.txt').open('x') as f:
    for x in (['uname','-m'],['ldd','--version'],['c++','--version'],['cmake','--version']):
        f.write(sp.check_output(x,text=True).splitlines()[0]+'\n')
print('SDK files',len(files),'links',len(links),'hash',sha(root/'SHA256SUMS'))
archive=R/'D6Adapter-Linux-x86_64.tar.gz'
sp.run(['tar','-C',root.parent,'-czf',archive,'sdk'],check=True)
(R/'archive.sha256').write_text(sha(archive)+'  '+archive.name+'\n')
print('SDK archive',archive.stat().st_size,sha(archive))
