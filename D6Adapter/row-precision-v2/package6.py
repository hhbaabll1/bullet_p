"""Add Step 5/6 consumers to a verified Step 4-style SDK. Never rewrite libraries."""
from pathlib import Path
import shutil,hashlib,json,sys,subprocess as sp,os
if not __debug__:raise SystemExit(2)
src=Path('/home/ai/wangky/physics/D6Adapter/response-v2')
j=Path(__file__).resolve().parent
w,r=map(lambda s:Path(s).resolve(),sys.argv[1:])
original=w/'package/sdk'
def run(*args,**kwargs):sp.run(args,check=True,**kwargs)
run('sha256sum','--quiet','-c','SHA256SUMS',cwd=original)
out=w/'row-sdk/sdk'
shutil.copytree(original,out,symlinks=True)
for p in ('tree','public2'):
    assert (out/p/'install/include/d6e/host.h').read_bytes()==(src/'host.h').read_bytes()
for f in ('fp5layout.c','fp5routes.cpp','fp5oracle.cpp','fp5life.cpp','fp5spin.cpp'):
    shutil.copyfile(src/f,out/'client'/f)
with (out/'client/CMakeLists.txt').open('a') as f:f.write('\n'+(src/'client.cmake').read_text())
with (out/'README.md').open('a') as f:
    f.write('\n## D6E 双精度准备专项 5\n\n新用法请看 client/fp5routes.cpp、fp5life.cpp、fp5spin.cpp。D6E_NATIVE 在 Host_double 显式开启，旧的 D6K 创建入口保留原版系数。D6E 不控制 TGS 内核算术开关。两套配置均运行 57 项安装验证。\n')
for p in ('tree','public2'):
    assert (out/p/'install/include/d6j/host.h').read_bytes()==(j/'host.h').read_bytes()
for f in ['fp6live.cpp','fp6replay.cpp','fp6vector.cpp','fp6life.cpp','fp6layout.c','fp6xyz.cpp','fp6edge.cpp']:
    shutil.copyfile(j/f,out/'client'/f)
for f in ['source.ops.csv','source.inputs.csv']:
    shutil.copyfile(src.parent/'results/d6-fp64-audit-01-03-20261219-1319/trace'/f,out/'client'/f)
shutil.copyfile(r/'xyz/xyz.bin',out/'client/xyz.bin')
shutil.copyfile(r/'final/ordered/reference.csv',out/'client/reference.csv')
with (out/'client/CMakeLists.txt').open('a') as f:f.write('\n'+(j/'client6.cmake').read_text())
with (out/'README.md').open('a') as f:
    f.write('\n## D6J 行运算专项 6\n\n在 <d6j/host.h> 查询 D6J_EXT_HOST。请参考 client/fp6live.cpp 和 fp6life.cpp。Host_double 可选 D6J_HOST64、D6J_MIXED64 或 D6J_SOURCE32。Host_float 只提供 D6J_SOURCE32。仅显式创建的外部预备 PGS 行进入标量运算。D6J 不改变宿主公共积分或 TGS。行兼容不能保证整场景和原版 FP32 逐位相同。含之前 57 项，最终每种配置 69 项。\n')
with (out/'SHA256SUMS').open('w') as f:
    for path in sorted(out.rglob('*')):
        if not path.is_file() or path.is_symlink() or path==out/'SHA256SUMS':continue
        print(hashlib.sha256(path.read_bytes()).hexdigest(),path.relative_to(out),sep='  ',file=f)
tar=r/'D6Adapter-PGS-Linux-x86_64.tar.gz'
run('tar','--sort=name','--mtime=@0','--owner=0','--group=0','-czf',str(tar),'sdk',cwd=out.parent)
work=w/'row sdk'
work.mkdir()
run('tar','-xzf',str(tar),'-C',work)
run('bash',work/'sdk/verify.sh',w/'rowclients')
for p in ('tree','public2'):
    for ext in ('.tests.log','.xml','.build.log'):
        shutil.copyfile(w/'rowclients'/(p+ext),r/('row-'+p+ext))
