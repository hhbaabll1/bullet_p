"""Produce a transportable audit artifact, excluding temporary objects and binaries."""
from pathlib import Path
import hashlib,subprocess,zipfile,sys,json,shutil
if not __debug__:raise RuntimeError('assertions required')
R=Path(sys.argv[1]).resolve()
S=Path(__file__).resolve().parent
assert R.parent==Path('/home/ai/wangky/physics/D6Adapter/results') and R.name.startswith('d6-fp64-audit-01-03-')
assert json.loads((R/'audit/summary.json').read_text())['investigation_passed']
assert (R/'audit.rc').read_text().strip()=='0'
subprocess.run(['sha256sum','--quiet','-c','SOURCE.sha256'],check=True,cwd=S)
subprocess.run(['bash','-n',S/'replay.sh'],check=True)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
for key,n in [('freeze1','freeze.py'),('analytic','analytic.py'),('tr1','trace.py'),('micro3','micro.py'),('early1','early.py'),('large','large.py'),('stage1','stage.py')]:
    d=R/('src-'+key)
    if d.is_dir():
        assert sha(d/n)==sha(S/n),n
        if (d/'common.py').exists():assert sha(d/'common.py')==sha(S/'common.py')
for n in ['HANDOFF.md','REPORT.md']:shutil.copyfile(S/n,R/n)
art={}
for p in sorted(S.iterdir()):
    if p.is_file():art['precision-audit-v1/'+p.name]=p
for n in ('freeze','analytic','trace','stage','microfinal','early','large','audit'):
    for p in sorted((R/n).rglob('*')):
        if p.is_file():art[str(p.relative_to(R))]=p
for p in sorted(R.iterdir()):
    if p.is_file() and p.suffix in ['.rc','.log','.git','.md']:
        art[p.name]=p
assert all(p.is_file() and not p.is_symlink() and not set(Path(n).parts)&{'..'} for n,p in art.items())
manifest=R/'SHA256SUMS'
with manifest.open('x',encoding='utf8') as f:
    for n,p in sorted(art.items()):f.write(sha(p)+'  '+n+'\n')
art['SHA256SUMS']=manifest
with zipfile.ZipFile(R/'audit.zip','x',zipfile.ZIP_DEFLATED,compresslevel=5,strict_timestamps=False) as z:
    for n,p in sorted(art.items()):z.write(p,n)
with zipfile.ZipFile(R/'audit.zip') as z:assert z.testzip() is None and len(z.infolist())==len(art)
(R/'archive.sha256').write_text(sha(R/'audit.zip')+'  audit.zip\n')
print(len(art),sha(R/'audit.zip'))
