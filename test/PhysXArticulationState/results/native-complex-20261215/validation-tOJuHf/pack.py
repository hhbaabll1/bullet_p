import sys,json,hashlib,tarfile,subprocess,difflib,zipfile,tempfile
from pathlib import Path
B,D=map(Path,sys.argv[1:])
expected=json.loads((D/'source-map.json').read_text())
def digest(b):return hashlib.sha256(b).hexdigest()
def run(*args,**kwargs):
    return subprocess.run(args,encoding='utf-8',check=True,**kwargs)
pre={}
for l in (D.parent/'baseline/source.sha256').read_text().splitlines():
    s,n=l.split(' ',1)
    pre[n]=s
assert (D/'exit.txt').read_text().strip()=='0'
assert (D/'impulse-audit.log').read_text().strip().endswith('198 comparisons, misses []')
assert (D/'test-summary.json').exists()
for mode in ('double','float'):
    assert (D/mode/'complex'/'summary.json').is_file()
    assert (D/mode/'complex.status').read_text().strip() in ('0','3')
assert all(Path(p).is_file() and digest(Path(p).read_bytes())==sha for p,sha in pre.items() if p not in expected)
patch=D/'step13.patch'
filemap=D/'modified-files.tsv'
with tempfile.TemporaryDirectory() as tmp,tarfile.open(B/'before.tar') as t:
    delta=[]
    files=['path\tadded\tremoved\tbefore_sha256\tafter_sha256']
    for name in sorted(expected):
        assert not Path(name).is_absolute() and '..' not in Path(name).parts
        original=t.extractfile(name).read() if name in pre else b''
        after=Path(name).read_bytes()
        assert digest(after)==expected[name],name
        assert after!=original,name
        if name in pre:
            assert digest(original)==pre[name]
            p=Path(tmp)/name
            p.parent.mkdir(parents=True,exist_ok=True)
            p.write_bytes(original)
        delta.append(f'diff --git a/{name} b/{name}\n')
        if name not in pre:delta.append('new file mode 100644\n')
        change=list(difflib.unified_diff(original.decode('utf8').splitlines(True),after.decode('utf8').splitlines(True),
                   'a/'+name if name in pre else '/dev/null','b/'+name))
        added=sum(s.startswith('+') for s in change[2:])
        removed=sum(s.startswith('-') for s in change[2:])
        for s in change:
            delta.append(s if s.endswith('\n') else s+'\n\\ No newline at end of file\n')
        files.append('\t'.join([name,str(added),str(removed),pre.get(name,'-'),expected[name]]))
    patch.write_text(''.join(delta))
    filemap.write_text('\n'.join(files)+'\n')
    run('git','apply','--reverse','--check',str(patch.resolve()))
    run('git','-c','core.whitespace=cr-at-eol','apply','--whitespace=error-all',str(patch.resolve()),cwd=tmp)
    for name,sha in expected.items():
        assert digest((Path(tmp)/name).read_bytes())==sha, (name, digest((Path(tmp)/name).read_bytes()), pre.get(name),sha)
    run('git','apply','--reverse',str(patch.resolve()),cwd=tmp)
    for name in expected:
        if name in pre:assert digest((Path(tmp)/name).read_bytes())==pre[name]
        else: assert not (Path(tmp)/name).exists()
(D/'patch-check.txt').write_text('git apply --reverse --check in project: PASS\nforward apply with cr-at-eol for original HANDOFF file --whitespace=error-all and reverse in temporary copy with SHA256 comparisons: PASS\n')
(D/'source-after.sha256').write_text(''.join(f'{sha}  {name}\n' for name,sha in sorted(expected.items())))
run('git','-C','../PhysX','diff','--quiet','--','physx/include','physx/source')
run('sha256sum','--quiet','-c',str(D/'source-after.sha256'))
run('bash','-n',str(D/'reproduce.sh'))
packed=D/'native-complex-evidence.zip'
with zipfile.ZipFile(packed,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
    for name in sorted(expected):
        z.write(name,'bullet_p/'+name)
    for base in [D,D.parent/'baseline']:
        for f in sorted(base.rglob('*')):
            if not f.is_file() or f.name.endswith(('.zip','.zip.sha256')):continue
            z.write(f,'results/'+str(f.relative_to(D.parent)))
with zipfile.ZipFile(packed) as z:
    assert not z.testzip()
    print('files',len(expected),'artifacts',len(z.namelist()),'archive bytes',packed.stat().st_size)
value=digest(packed.read_bytes())
print(value)
(D/(packed.name+'.sha256')).write_text(value+'  '+packed.name+'\n')
print('\n'.join('\t'.join(line.split('\t')[:3]) for line in files))

