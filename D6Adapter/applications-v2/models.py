"""Get the exact fixed MJCF and accompanying geometry. No external code is run."""
import hashlib,io,tarfile,urllib.request,json,sys
from pathlib import Path
root=Path(sys.argv[1]).resolve()
root.mkdir(exist_ok=True,parents=True)
url='https://codeload.github.com/pollen-robotics/microduck_rl/tar.gz/8dfc08f33d408e62ca2e9d3ec107d0acbe747a91'
params='https://raw.githubusercontent.com/fanhao375/microduck-replica/master/software/training/src/mjlab_microduck/robot/hd1910/1910_m6.json'
def store(name,b):
    p=(root/name).resolve()
    assert p.is_relative_to(root)
    p.parent.mkdir(parents=True,exist_ok=True)
    if not p.exists():p.write_bytes(b)
    assert p.read_bytes()==b
    return hashlib.sha256(b).hexdigest()
sha={}
data=urllib.request.urlopen(url,timeout=100).read()
with tarfile.open(fileobj=io.BytesIO(data),mode='r:gz') as z:
    for t in z:
        name=t.name.partition('/')[2]
        if not t.isfile() or not (name.startswith('src/mjlab_microduck/robot/microduck/') or name in ('LICENSE','LICENSE-MODELS.md')):continue
        if name.endswith(('.py','.sh')):continue
        n=name.removeprefix('src/mjlab_microduck/')
        sha[n]=store(n,z.extractfile(t).read())
assert sha['robot/microduck/robot_walk.xml']=='80fc4424ed71e430ec4919110dfdb5c714dc1c4e1138e1832a16865cf31eb8c8'
p=urllib.request.urlopen(params,timeout=45).read()
assert hashlib.sha256(p).hexdigest()=='ef2d51adfb1cc0831b9b02ca19aa9176fceecdf725148d084378d7d9a64afceb'
sha['robot/hd1910/1910_m6.json']=store('robot/hd1910/1910_m6.json',p)
print('model',len(sha),'params',sha['robot/hd1910/1910_m6.json'])
store('provenance.json',(json.dumps(dict(model=url,parameters=params,files=sha),indent=2)+'\n').encode())
