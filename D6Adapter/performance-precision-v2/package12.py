#!/usr/bin/env python3
"""Seal a standalone, offline-verifiable performance result."""
import csv,hashlib,json,zipfile,subprocess as sp,shutil,sys,os
from pathlib import Path
from statistics import median
if not __debug__:raise RuntimeError('assertions required')
s=Path(__file__).resolve().parent
r,w=(Path(v).resolve(strict=True) for v in sys.argv[1:3])
a=Path('/home/ai/wangky/physics/D6Adapter')
p=a/'performance-v2'
def sha(f):
    with f.open('rb') as fp:return hashlib.file_digest(fp,'sha256').hexdigest()
def check(root,filename='SOURCE.sha256'):
    sp.run(['sha256sum','--quiet','-c',filename],cwd=root,check=True)
def rows(n):
    with (r/n).open(newline='') as f:return list(csv.DictReader(f))
def obj(n):return json.loads((r/n).read_text())
check(s)
check(p)
assert sha(s/'audit.py')==sha(p/'cost/audit.py')
for d,n in [('bind','build12.py'),('fx','fixed12.py'),('scan','measure12.py'),('val','confirm12.py')]:
    if (r/('src-'+d)).exists():assert sha(s/n)==sha(r/('src-'+d)/n)
sp.run(['bash','-n',s/'replay.sh'],check=True)
with (r/'offline.log').open('w') as f:sp.run([sys.executable,'-B',s/'offline12.py',r],stdout=f,check=True)
print((r/'offline.log').read_text())
fixed=obj('fixed/summary.json')
points=rows('precision/validated.csv')
old=obj('cost/summary.json')
scan=obj('precision/summary.json')
assert len(points)==scan['qualified']==180
conf=rows('confirmation/summary.csv')
route=obj('routes/summary.json')
regress=[t for t in conf if t['watch_3pct']=='1' and not t['route'].startswith('source_')]
gate=dict(run=r.name,execution='PASS',all_targets_measured=len(points)==180,
    previous_strict_numerical_gate='OPEN',fixed_source_acceptance_complete=all(t==96 for t in fixed['passed'].values()),
    fixed=fixed,selected=scan,standard=old,shared_fixed=route['decisions'],
    watch_center=regress,watch_tail=[v for v in conf if v['tail_watch_5pct']=='1'],
    original_reference='FP32 only',source_changes='independent consumers only')
if '--check' in sys.argv:sys.exit(0)
assert not any((r/k).exists() for k in ('bundle.sha256','audit.zip','performance-precision-v2','gate.json'))
shutil.copytree(s,r/'performance-precision-v2')
for n in ('REPORT.md','HANDOFF.md'):
    shutil.copy2(s/n,r/n)
(r/'gate.json').write_text(json.dumps(gate,indent=2)+'\n')
(r/'dashboard.html').write_text((s/'view.html.in').read_text().replace('__POINTS__',json.dumps(points,ensure_ascii=False).replace('</','<\\/')))
copy=r/'original-protocol'
for n in ['cost','routes','fixed','tools']:
    (copy/n).mkdir(parents=True)
    for f in (p/n).iterdir():
        if f.is_file() and (n!='tools' or f.name=='frozen.sh'):shutil.copy2(f,copy/n/f.name)
shutil.copy2(p/'SOURCE.sha256',copy)
for folder in ('cost','routes'):
    for n in ('build.log','inputs.sha256'):
        if (w/folder/n).is_file() and not (r/folder/n).is_file():shutil.copy2(w/folder/n,r/folder/n)
files=[]
def add(f):
    assert f.is_file() and not f.is_symlink(),f
    files.append(f.relative_to(r).as_posix())
for n in ('performance-precision-v2','original-protocol','cost','routes','protected','precision-build','fixed-build',
          'frozen','precision','fixed','confirmation','fixed-smoke','smoke'):
    for f in (r/n).rglob('*'):
        if f.is_file():add(f)
for n in ('gate.json','dashboard.html','REPORT.md','HANDOFF.md','before.git','after.git','start.time','offline.log'):
    add(r/n)
for n in 'before build original bind fxbuild smoke extra fixed confirmation after cost cost-audit routes protect'.split():
    for e in ['log','rc']:add(r/(n+'.'+e))
assert len(set(files))==len(files)
manifest=''.join(sha(r/n)+'  '+n+'\n' for n in sorted(files))
(r/'bundle.sha256').write_text(manifest)
check(r,'bundle.sha256')
with zipfile.ZipFile(r/'audit.zip','x',compression=zipfile.ZIP_DEFLATED,compresslevel=4,strict_timestamps=False) as z:
    for k in sorted(files):z.write(r/k,k)
    z.writestr('SHA256SUMS',manifest)
print('SEALED',len(files),sha(r/'audit.zip'))
if not gate['fixed_source_acceptance_complete']:sys.exit(3)
if regress:sys.exit(4)
