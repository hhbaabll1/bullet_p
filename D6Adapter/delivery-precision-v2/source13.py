"""Ship only allowlisted adapter files. No supplier worktrees, installations or runs."""
from pathlib import Path
import hashlib,sys,os,subprocess as sp,tarfile
if not __debug__:raise SystemExit(2)
w,r=map(Path,sys.argv[1:]);a=w.parents[1]
here=Path(__file__).resolve().parent
prior=a/'results/d6-external-v2-step21-20261219-0428'
out=r/'D6Adapter-FP64-source.tar.gz'
assert not out.exists()
files={}
def add(rel,p,expected=None):
    assert not Path(rel).is_absolute() and '..' not in Path(rel).parts and rel not in files and p.is_file() and not p.is_symlink(),rel
    assert p.resolve().is_relative_to(a) and not rel.startswith(('results/','build/'))
    h=hashlib.sha256(p.read_bytes()).hexdigest()
    assert expected is None or expected==h,rel
    files[rel]=(p,h)
def subset(path,manifest,folder):
    for line in manifest.read_text().splitlines():
        h,n=line.split('  ',1)
        add(folder+n,path/n,h)
    if folder:add(folder+'SOURCE.sha256',manifest)
subset(a,prior/'external-source.sha256','')
assert len(files)==530
for name in 'delivery-v2 precision-audit-v1 precision-v2 response-v2 row-precision-v2 cache-precision-v2 phase-precision-v2 integration-precision-v2 spatial-precision-v2 route-validation-v2 performance-precision-v2 delivery-precision-v2'.split():
    base=a/name if name!='delivery-precision-v2' else here
    subset(base,base/'SOURCE.sha256',name+'/')
def reset(i):
    i.uid=i.gid=i.mtime=0;i.uname=i.gname=''
    i.mode=0o755 if i.name.endswith('.sh') else 0o644
    i.pax_headers={}
    return i
with tarfile.open(out,'x:gz',compresslevel=6) as t:
    for key,(p,_) in sorted(files.items()):t.add(p,arcname='D6Adapter/'+key,recursive=False,filter=reset)
with (r/'source.sha256').open('x') as f:
    for key,(_,h) in sorted(files.items()):print(h,key,sep='  ',file=f)
print('SOURCE',len(files),'files',out.stat().st_size,'bytes')
