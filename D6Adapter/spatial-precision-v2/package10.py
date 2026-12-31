"""Add Step 5/6/7/8/9/10 consumers to a verified Step 4-style SDK. Never rewrite libraries."""
from pathlib import Path
import shutil,hashlib,json,sys,subprocess as sp,os
if not __debug__:raise SystemExit(2)
src=Path('/home/ai/wangky/physics/D6Adapter/response-v2')
j=src.parent/'row-precision-v2'
s=src.parent/'cache-precision-v2'
h=src.parent/'phase-precision-v2'
v=src.parent/'integration-precision-v2'
here=Path(__file__).resolve().parent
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
for p in ('tree','public2'):
    assert (out/p/'install/include/d6w/host.h').read_bytes()==(s/'host.h').read_bytes()
for f in ['fp7phase.cpp','fp7routes.cpp','fp7basis.cpp','fp7state.cpp','fp7bounds.cpp','fp7layout.c']:
    shutil.copyfile(s/f,out/'client'/f)
with (out/'client/CMakeLists.txt').open('a') as f:f.write('\n'+(s/'client7.cmake').read_text())
with (out/'README.md').open('a') as f:
    f.write('\n## D6W 冲量缓存与换基专项 7\n\n使用 <d6w/host.h> 和 D6W_EXT_HOST。使用 D6J 创建关节后，调用 D6W.configure 启用。参见 client/fp7routes.cpp、fp7phase.cpp 和 fp7basis.cpp。D6C 的旧配置入口会切回兼容缓存。D6W.read 返回实际双阶段种子和完整缓存。含之前 69 项，每个配置共测试 79 项。无需连接服务器。\n')
for p in ('tree','public2'):
    assert (out/p/'install/include/d6h/host.h').read_bytes()==(h/'host.h').read_bytes()
for f in ['fp8phase.cpp','fp8feedback.cpp','fp8cross.cpp','fp8layout.c']:
    shutil.copyfile(h/f,out/'client'/f)
with (out/'client/CMakeLists.txt').open('a') as f:f.write('\n'+(h/'client8.cmake').read_text())
with (out/'README.md').open('a') as f:
    f.write('\n## D6H 双阶段专项 8\n\n查询 <d6h/host.h> 中的 D6H_EXT_HOST。先用 D6J 创建外部 PGS 关节，需要暖启动时通过 D6W 配置。D6H.step 采用 D6TOptionsV2，D6H.read 读取阶段边界和反馈。参见 client/fp8phase.cpp、fp8feedback.cpp、fp8cross.cpp。D6T.step 继续使用旧流程。含之前 79 项，每种配置共测试 86 项。\n')
for p in ('tree','public2'):
    assert (out/p/'install/include/d6v/host.h').read_bytes()==(v/'host.h').read_bytes()
for f in ['fp9motion.cpp','fp9shared.cpp','fp9state.cpp','fp9layout.c']:
    shutil.copyfile(v/f,out/'client'/f)
with (out/'client/CMakeLists.txt').open('a') as f:f.write('\n'+(v/'client9.cmake').read_text())
with (out/'README.md').open('a') as f:
    f.write('\n## D6V 连续状态专项 9\n\n使用 <d6v/host.h> 和 D6V_EXT_HOST 查询连续积分接口。D6J 创建关节，D6W 配置缓存，D6V.step 以 D6TOptionsV2 步进。D6V.read 读取位姿、逆惯量与双阶段记录。独占 SOURCE32 执行原版三维积分，混用端保留宿主精度。参考 client/fp9motion.cpp、fp9shared.cpp、fp9state.cpp。每套安装 93 项。\n')
for p in ('tree','public2'):
    assert (out/p/'install/include/d6z/host.h').read_bytes()==(here/'host.h').read_bytes()
for f in ('fp10state.cpp','fp10reference.cpp','fp10shared.cpp','fp10geometry.cpp','fp10layout.c'):
    shutil.copyfile(here/f,out/'client'/f)
with (out/'client/CMakeLists.txt').open('a') as f:f.write('\n'+(here/'client10.cmake').read_text())
with (out/'README.md').open('a') as f:
    f.write("""
## D6Z 大场景坐标专项 10

双精度程序通过 d6z/host.h 查询 D6Z_EXT_HOST。沿用 D6J_HOST64 或 D6J_MIXED64 创建关节、D6W 配置缓存。调用 spatial.step 时选择 D6Z_RELATIVE64，以双精度计算关节锚点差并按原 D6 构行，保留双精度积分。复现原版位置舍入可选 D6Z_GRID32，仅限独立 D6 PGS，三轴中心位置的更新按 FP32 运算。该选项会舍去小运动。D6V.read 给出积分前后状态，D6Z.read 给出位置字节数、构行次序和真实锚点差。详见 client/fp10geometry.cpp、fp10shared.cpp、fp10state.cpp、fp10reference.cpp。两份安装各 99 项。
""")
with (out/'SHA256SUMS').open('w') as f:
    for path in sorted(out.rglob('*')):
        if not path.is_file() or path.is_symlink() or path==out/'SHA256SUMS':continue
        print(hashlib.sha256(path.read_bytes()).hexdigest(),path.relative_to(out),sep='  ',file=f)
tar=r/'D6Adapter-Spatial-Linux-x86_64.tar.gz'
run('tar','--sort=name','--mtime=@0','--owner=0','--group=0','-czf',str(tar),'sdk',cwd=out.parent)
work=w/'row sdk'
work.mkdir()
run('tar','-xzf',str(tar),'-C',work)
run('bash',work/'sdk/verify.sh',w/'spatialclients')
for p in ('tree','public2'):
    for ext in ('.tests.log','.xml','.build.log'):
        shutil.copyfile(w/'spatialclients'/(p+ext),r/('spatial-'+p+ext))
