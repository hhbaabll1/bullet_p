from pathlib import Path
import hashlib,json,urllib.request,zipfile,concurrent.futures,sys,shutil
pinned={
  "cmake-3.31.6-py3-none-win_amd64.whl": "bbaed969cef3c427f4f17591feb28db4ae595e3a4bbd45cb35522cee14df6a32",
  "ninja-1.11.1.4-py3-none-win_amd64.whl": "4617b3c12ff64b611a7d93fd9e378275512bb36eff8babff7c83f5116b4f8d66",
  "ziglang-0.13.0-py3-none-win_amd64.whl": "b64b2aa936ebbfeecfbb2611df331a5474edebe1246b98c2f56d6ae4d58b71fc"
}
if not __debug__: raise RuntimeError('SHA checks require assertions')
def wheel(spec):
    name,ver=spec.split('==')
    d=json.load(urllib.request.urlopen('https://pypi.org/pypi/%s/%s/json'%(name,ver),timeout=20))
    w,=[u for u in d['urls'] if u['filename'].endswith('win_amd64.whl')]
    assert pinned[w['filename']]==w['digests']['sha256']
    assert w['url'].startswith('https://files.pythonhosted.org/')
    dst=Path('packages')/w['filename'];dst.parent.mkdir(exist_ok=True)
    if not dst.is_file() or dst.stat().st_size!=w['size']:
        with urllib.request.urlopen(w['url'],timeout=120) as i,dst.open('wb') as o:shutil.copyfileobj(i,o,1<<20)
    assert hashlib.sha256(dst.read_bytes()).hexdigest()==w['digests']['sha256']
    print(w['filename'],w['size'],w['digests']['sha256'],flush=True)
    dst.with_suffix('.json').write_text(json.dumps(dict(filename=dst.name,url=w['url'],sha256=w['digests']['sha256']),indent=2))
    with zipfile.ZipFile(dst) as z:
        for p in z.namelist(): assert not p.startswith('/') and '..' not in Path(p).parts
        z.extractall('tools')
with concurrent.futures.ThreadPoolExecutor(4) as pool:list(pool.map(wheel,sys.argv[1:]))
