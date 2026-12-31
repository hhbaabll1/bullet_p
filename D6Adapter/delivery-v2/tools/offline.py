"""Verify a delivered review directory and optionally the separate Linux SDK."""
from pathlib import Path
import hashlib,sys,subprocess as sp,tempfile,json,tarfile
if not __debug__:raise SystemExit('Use python without -O')
S=Path(__file__).resolve().parent.parent
R=S.parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def manifest(root,n):
    count=0
    for line in (root/n).read_text(encoding='utf-8').splitlines():
        h,f=line.split('  ',1)
        p=(root/f).resolve()
        assert p.is_relative_to(root) and p.is_file() and sha(p)==h,f
        count+=1
    print(n,count)
manifest(R,'SHA256SUMS')
manifest(S,'SOURCE.sha256')
sp.run([sys.executable,'-B',S/'ledger/run.py','--verify',S/'evidence'],check=True)
with tempfile.TemporaryDirectory() as t:
    dest=Path(t)/'matrix'
    sp.run([sys.executable,'-B',S/'matrix/run.py',S/'evidence',R/'review/current.json',dest],check=True)
    for f in dest.iterdir():assert sha(f)==sha(R/'review/matrix'/f.name),f.name
gate=json.loads((R/'review/gate.json').read_text(encoding='utf-8'))
assert sha(R/'history/install.tar.gz')==gate['history_archive_sha256']
if len(sys.argv)>1:
    sdk=Path(sys.argv[1])
    assert sha(sdk)==gate['sdk_sha256']
    with tarfile.open(sdk,'r|gz') as z:
        seen=set()
        files={}
        syms={}
        for m in z:
            assert m.name not in seen and (m.name=='sdk' or m.name.startswith('sdk/')) and '..' not in Path(m.name).parts
            seen.add(m.name)
            n=m.name[4:]
            if m.issym():syms[n]=m.linkname
            elif m.isfile():
                data=z.extractfile(m).read()
                files[n]=hashlib.sha256(data).hexdigest()
                if n=='SHA256SUMS':lines=data.decode().splitlines()
                if n=='LINKS.json':links=json.loads(data)
            else:assert m.isdir()
        assert links==syms
        assert {line[66:] for line in lines}|{'SHA256SUMS'}==set(files)
        for line in lines:
            h,n=line.split('  ',1)
            assert files[n]==h,n
        print('SDK regular files',len(files),'symlinks',len(links))
print('Offline integrity OK. Solver acceptance strict_passed =',gate['strict_passed'])
