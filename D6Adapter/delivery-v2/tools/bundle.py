"""Package only the selected external project sources and audit artifacts."""
import csv,sys,zipfile,tarfile,hashlib,shutil,json
from pathlib import Path
if not __debug__:raise SystemExit('Use python without -O')
R=Path(sys.argv[1]).resolve()
A=R.parents[1]
S=Path(__file__).resolve().parent.parent
assert S==A/'delivery-v2'
gate=json.loads((R/'review/gate.json').read_text())
assert gate['sdk_install_accepted'] and int((R/'review.rc').read_text())==(0 if gate['strict_passed'] else 3)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
for n in ('REPORT.md','HANDOFF.md'):
    shutil.copyfile(S/n,R/n)
src='CMakeLists.txt README.md cmake examples include packaging src tests tools docs host-hooks-v1 external-v2 original-v2 construction-v2 preprocessing-v2 backend-v2 row-v2 cache-v2 phase-v2 mode-one-v2 interleaved-v2 tgs-v2 contact-v2 lifecycle-v2 tree-v2 history-v2 acceptance-v2 performance-v2'.split()
def allfiles(p):
    return sorted(k for k in ([p] if p.is_file() else p.rglob('*')) if k.is_file() and '__pycache__' not in k.parts and k.suffix!='.pyc')
with tarfile.open(R/'external-source.tar.gz','x:gz') as tar, (R/'external-source.sha256').open('x') as h:
    for n in src:
        assert (A/n).exists()
        for p in allfiles(A/n):
            assert not p.is_symlink() and p.resolve().is_relative_to(A)
            name=str(p.relative_to(A))
            assert '.git' not in p.parts and p.name not in ['.env','id_rsa','id_ed25519'] and p.suffix not in ['.key','.pem']
            tar.add(p,'D6Adapter/'+name,recursive=False)
            h.write(sha(p)+'  '+name+'\n')
items={}
def add(p,name):
    assert p.is_file() and not p.is_symlink() and name not in items and '..' not in Path(name).parts
    items[name]=p
for p in allfiles(S):add(p,'delivery-v2/'+str(p.relative_to(S)))
main='host host-san batch batch-san loads loads-san relink public2 examples history shipped pack1 numeric origins baseline review'.split()
keys=set(main+'before after final original original-san measure-build public2-validation rebuild rebuild-commands'.split())
for n in main:
    for p in allfiles(R/n):
        if p.name!='D6Adapter-Linux-x86_64.tar.gz':add(p,str(p.relative_to(R)))
for p in R.iterdir():
    if p.is_file() and p.suffix in ('.rc','.log','.git'):
        add(p,p.name if p.stem in keys else 'initial-attempts/'+p.name)
for n in ['external-source.tar.gz','external-source.sha256','REPORT.md','HANDOFF.md']:add(R/n,n)
with (R/'SHA256SUMS').open('x',encoding='utf-8') as out:
    for n,p in sorted(items.items()):out.write(sha(p)+'  '+n+'\n')
add(R/'SHA256SUMS','SHA256SUMS')
z=R/'step21.zip'
with zipfile.ZipFile(z,'x',zipfile.ZIP_DEFLATED,compresslevel=5) as bundle:
    for n,p in sorted(items.items()):bundle.write(p,n)
with zipfile.ZipFile(z) as check:assert check.testzip() is None and len(check.namelist())==len(items)
with (R/'delivery.sha256').open('x') as f:
    for n in ['step21.zip','D6Adapter-Linux-x86_64.tar.gz']:
        f.write(sha(R/n)+'  '+n+'\n')
print(len(items),'entries',z.stat().st_size,'bytes',sha(z))
