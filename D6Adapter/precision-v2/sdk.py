"""Repackage both fresh host profiles against the frozen, verified dependencies."""
from pathlib import Path
import sys, hashlib, json, subprocess as sp, shutil, os
r,w,base=map(Path,sys.argv[1:])
assert __debug__
src=Path(__file__).resolve().parent
out=w/'package/sdk'
out.mkdir(parents=True)
sp.run(['sha256sum','--quiet','-c','SHA256SUMS'],cwd=base,check=True)
links=lambda d:{str(p.relative_to(d)):os.readlink(p) for p in d.rglob('*') if p.is_symlink()}
assert json.loads((base/'LINKS.json').read_text())==links(base)
for n in ['batch','client','deps','licenses']:
    shutil.copytree(base/n,out/n,symlinks=True)
for n in ['verify.sh','README.md']:
    shutil.copy2(base/n,out/n)
for profile,build in [('tree','final'),('public2','public2')]:
    dst=out/profile/'install'
    shutil.copytree(w/build/'install',dst,symlinks=True)
    sp.run(['sha256sum','--quiet','-c',r/build/'install.sha256'],cwd=dst,check=True)
    cfg=dst/'lib/cmake/D6Construction/D6ConstructionConfig.cmake'
    txt=cfg.read_text()
    old='set(D6B_HOST_ROOT "/home/ai/wangky/physics/bullet_p")'
    assert txt.count(old)==1
    cfg.write_text(txt.replace(old,'get_filename_component(D6B_HOST_ROOT "${_prefix_d6b}/../../deps" ABSOLUTE)'))
    assert (dst/'include/d6n/host.h').read_bytes()==(w/'final/precision/include/d6n/host.h').read_bytes()
for f in ['routes.cpp','boundary.cpp','numeric.hpp','c11.c']:
    shutil.copy2(src/f,out/'client'/('precision_'+f if f=='routes.cpp' else f))
with (out/'client/CMakeLists.txt').open('a') as c:
    c.write("""
add_executable(d6n_layout c11.c)
target_include_directories(d6n_layout PRIVATE "${prefix}/include")
target_compile_options(d6n_layout PRIVATE -std=c11 -Wall -Wextra -Werror)
add_test(NAME d6n_layout COMMAND d6n_layout)
foreach(p float double)
  foreach(t precision_routes boundary)
    add_executable(${t}_${p} ${t}.cpp)
    target_link_libraries(${t}_${p} PRIVATE D6B::Host_${p})
    add_test(NAME ${t}_${p} COMMAND ${t}_${p} "${plugin}" "${CMAKE_CURRENT_BINARY_DIR}/${p}.state")
  endforeach()
endforeach()
""")
with (out/'README.md').open('a') as f:
    f.write('\n## D6N 双精度专项 4\n\n在 tree 和 public2 两种配置中使用 <d6n/host.h>。client/precision_routes.cpp 演示完整调用。新增 5 个消费测试。旧接口不变，原版参数、约束行和策略缓存仍为 FP32，宿主按链接库确定精度。D6N_EXACT 只约束所请求的转换。原版双阶段断裂比较使用 D6N_PHASE_BREAK。未解决双精度求解偏差。\n')
for name in links(out):
    assert (out/name).resolve(strict=True).is_relative_to(out)
assert links(out)==links(base)
(out/'LINKS.json').write_text(json.dumps(links(out),sort_keys=True,indent=2)+'\n')
with (out/'SHA256SUMS').open('x') as f:
    for p in sorted(out.rglob('*')):
        if p.is_symlink() or not p.is_file() or p==out/'SHA256SUMS':continue
        assert b'/home/ai/wangky/' not in p.read_bytes() if p.suffix in ['.cmake','.cpp','.hpp','.h','.c'] else True
        print(hashlib.sha256(p.read_bytes()).hexdigest(),p.relative_to(out),sep='  ',file=f)
sp.run(['tar','--sort=name','--mtime=@0','--owner=0','--group=0','-czf',r/'D6Adapter-precision-Linux-x86_64.tar.gz','sdk'],cwd=out.parent,check=True)
print('PASS two profiles and batch with matching symlinks, fresh receipts and relative dependencies')
