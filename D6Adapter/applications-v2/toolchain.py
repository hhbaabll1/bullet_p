"""Extract pinned Ubuntu archives privately, without changing the system."""
import concurrent.futures,hashlib,os,subprocess as sp,urllib.request as u
from pathlib import Path
W=Path(os.environ['W'])
def fetch(name):
    meta=sp.check_output(['apt-cache','show','--no-all-versions',name],text=True)
    info=dict(s.split(': ',1) for s in meta.splitlines() if ': ' in s)
    path=info['Filename']
    pkg=W/Path(path).name
    for domain in ['archive.ubuntu.com','mirrors.tuna.tsinghua.edu.cn','mirrors.edge.kernel.org','mirrors.aliyun.com']:
        try:
            if not pkg.exists():
                data=u.urlopen('https://'+domain+'/ubuntu/'+path,timeout=75).read()
                assert hashlib.sha256(data).hexdigest()==info['SHA256']
                pkg.write_bytes(data)
            assert hashlib.sha256(pkg.read_bytes()).hexdigest()==info['SHA256']
            print(name,info['Version'],info['SHA256'],flush=True)
            return pkg
        except Exception as e:print(name,domain,e,flush=True)
    raise RuntimeError(name)
names='binutils-mingw-w64-x86-64 mingw-w64-common mingw-w64-x86-64-dev gcc-mingw-w64-base gcc-mingw-w64-x86-64-posix-runtime gcc-mingw-w64-x86-64-posix g++-mingw-w64-x86-64-posix wine64 libwine'.split()
with concurrent.futures.ThreadPoolExecutor(4) as pool:
    for path in pool.map(fetch,names):
        sp.run(['dpkg-deb','-x',path,W/'tools'],check=True)
