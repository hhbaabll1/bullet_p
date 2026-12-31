"""Install the independently rebuilt profiles and qualify the final consumer bundle."""
import sys,json,subprocess as sp,hashlib,os,shutil
from pathlib import Path
if not __debug__:raise SystemExit(2)
w,r=map(Path,sys.argv[1:])
a=w.parents[1];here=Path(__file__).resolve().parent
src=w/'row-sdk/sdk';dst=w/'sdk13/sdk'
def links(d):return {str(f.relative_to(d)):os.readlink(f) for f in d.rglob('*') if f.is_symlink()}
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def manifest(d):return {str(f.relative_to(d)):sha(f) for f in sorted(d.rglob('*')) if f.is_file() and not f.is_symlink() and f!=d/'SHA256SUMS'}
sp.run(['sha256sum','--quiet','-c','SHA256SUMS'],cwd=src,check=True)
assert links(src)==json.loads((src/'LINKS.json').read_text())
assert links(w/'batch/install')==links(src/'batch/install') and manifest(w/'batch/install')==manifest(src/'batch/install')
shutil.copytree(src,dst,symlinks=True)
for profile,flavour in [('tree','final'),('public2','public2'),('batch','batch')]:
    installed=w/flavour/'install';packed=dst/profile/'install'
    f=manifest(installed);g=manifest(packed)
    assert f.keys()==g.keys() and links(installed)==links(packed)
    diff=[k for k in f if f[k]!=g[k]]
    assert diff==([] if profile=='batch' else ['lib/cmake/D6Construction/D6ConstructionConfig.cmake']),diff
    print(profile,len(f),'files checked. Relocated configuration',diff)
for n in ('abi13.c','abi13.cpp','abi13.cmake'):
    shutil.copyfile(here/n,dst/'client'/n)
shutil.copyfile(a/'route-validation-v2/four.cpp',dst/'client/four.cpp')
with (dst/'client/CMakeLists.txt').open('a') as f:
    f.write('''
include("${CMAKE_CURRENT_SOURCE_DIR}/abi13.cmake")
add_executable(fp13_four four.cpp)
target_link_libraries(fp13_four PRIVATE D6B::Host_double dl)
target_compile_options(fp13_four PRIVATE -ffp-contract=off)
add_test(NAME fp13_four COMMAND fp13_four "${plugin}" "${CMAKE_CURRENT_BINARY_DIR}/frames.csv" "${CMAKE_CURRENT_BINARY_DIR}/events.csv")
''')
readme=dst/'README.md'
(dst/'client/HISTORY.md').write_text('下列版本记录仅供查阅。专项 13 每套安装包含 102 项。\n\n'+readme.read_text())
client=dst/'client/README.md'
client.write_text(client.read_text().replace('有 45 个注册测试','有 102 个注册测试'))
readme.write_text((here/'GUIDE.md').read_text())
for n in links(dst):
    assert not Path(os.readlink(dst/n)).is_absolute() and (dst/n).resolve(strict=True).is_relative_to(dst)
for k in manifest(dst):
    if k.endswith(('.h','.cpp','.c','.cmake','.hpp','CMakeLists.txt')):
        assert b'/home/ai/wangky/' not in (dst/k).read_bytes(),k
(dst/'SHA256SUMS').write_text(''.join(v+'  '+k+'\n' for k,v in manifest(dst).items()))
archive=r/'D6Adapter-FP64-SDK-Linux-x86_64.tar.gz'
assert not archive.exists()
sp.run(['tar','--sort=name','--mtime=@0','--owner=0','--group=0','-czf',archive,'sdk'],cwd=dst.parent,check=True)
print('SDK',sha(archive),len(manifest(dst)),'files',len(links(dst)),'links')
