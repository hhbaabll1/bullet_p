"""Add Step 5 consumers to a verified Step 4-style SDK. Never rewrite libraries."""
from pathlib import Path
import shutil,hashlib,json,sys,subprocess as sp,os
if not __debug__:raise SystemExit(2)
src=Path(__file__).resolve().parent
w,r=map(lambda s:Path(s).resolve(),sys.argv[1:])
original=w/'package/sdk'
def run(*args,**kwargs):sp.run(args,check=True,**kwargs)
run('sha256sum','--quiet','-c','SHA256SUMS',cwd=original)
out=w/'distribution/sdk'
shutil.copytree(original,out,symlinks=True)
for p in ('tree','public2'):
    assert (out/p/'install/include/d6e/host.h').read_bytes()==(src/'host.h').read_bytes()
for f in ('fp5layout.c','fp5routes.cpp','fp5oracle.cpp','fp5life.cpp','fp5spin.cpp'):
    shutil.copyfile(src/f,out/'client'/f)
with (out/'client/CMakeLists.txt').open('a') as f:f.write('\n'+(src/'client.cmake').read_text())
with (out/'README.md').open('a') as f:
    f.write('\n## D6E 双精度准备专项 5\n\n新用法请看 client/fp5routes.cpp、fp5life.cpp、fp5spin.cpp。D6E_NATIVE 在 Host_double 显式开启，旧的 D6K 创建入口保留原版系数。D6E 不控制 TGS 内核算术开关。两套配置均运行 57 项安装验证。\n')
with (out/'SHA256SUMS').open('w') as f:
    for path in sorted(out.rglob('*')):
        if not path.is_file() or path.is_symlink() or path==out/'SHA256SUMS':continue
        print(hashlib.sha256(path.read_bytes()).hexdigest(),path.relative_to(out),sep='  ',file=f)
tar=r/'D6Adapter-effective-Linux-x86_64.tar.gz'
run('tar','--sort=name','--mtime=@0','--owner=0','--group=0','-czf',str(tar),'sdk',cwd=out.parent)
work=w/'effective sdk'
work.mkdir()
run('tar','-xzf',str(tar),'-C',work)
run('bash',work/'sdk/verify.sh',w/'fp5clients')
for p in ('tree','public2'):
    for ext in ('.tests.log','.xml','.build.log'):
        shutil.copyfile(w/'fp5clients'/(p+ext),r/('fp5-'+p+ext))
