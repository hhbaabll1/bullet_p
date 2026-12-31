"""Seal a portable, read-only subset of evidence after testing both packages."""
import sys,json,shutil,zipfile,hashlib,os,re,subprocess as sp,tempfile
from pathlib import Path
if not __debug__:raise RuntimeError('assertions required')
w,r=map(Path,sys.argv[1:3])
src=Path(__file__).resolve().parent
a=w.parents[1];p12=a/'results/d6-fp64-step12-20261221-01'
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def read(f):return f.read_text(encoding='utf-8')
def job(cmd,**kwargs):sp.run(cmd,check=True,**kwargs)
job(['sha256sum','--quiet','-c','SOURCE.sha256'],cwd=src)
job(['bash','-n',src/'replay.sh'])
for stage in ('client','probe','measure','install'):
    st=r/('src-'+stage)
    if not st.exists():continue
    job(['sha256sum','--quiet','-c','SOURCE.sha256'],cwd=st)
    for f in st.iterdir():
        if f.name=='SOURCE.sha256' or (stage=='client' and f.name in ('GUIDE.md','sdk13.py')):continue
        assert sha(f)==sha(src/f.name),f
jobs='before freeze normal checked batch batchsan examples history compat relink phases workers fixtures boundary controls four four_checked axes sdklib safe motion crosswidth paired linked large reference grids four_tree four_public2 analysis probe measure release unpack clean review after'.split()
assert all(read(r/(k+'.rc')).strip()=='0' for k in jobs)
assert read(r/'numeric.rc').strip()=='1' and 'BOTH GIT + BUILD CONFIG UNCHANGED' in read(r/'after.log')
for d in ('final','public2'):
    job(['sha256sum','-c','--quiet',r/d/'install.sha256'],cwd=w/d/'install')
job(['sha256sum','-c','--quiet','SHA256SUMS'],cwd=w/'final qualification/sdk')
for p in ('tree','public2'):
    for n in ('frames.csv','events.csv'):
        assert sha(w/'final qualification/clients'/p/n)==sha(r/'four'/n)
v=json.loads(read(r/'review/summary.json'))
tests={k:184 for k in ('final/results.xml','checked/results.xml','relink/results.xml')}
tests['history/consumer.xml']=1
for k in ('tree','public2'):
    tests['clean/'+k+'.xml']=102
    tests['installed/'+k+'.xml']=5
    tests['spatial-'+k+'.xml']=99
    tests['baseline/'+k+'.xml']=102
gate=dict(run=r.name,delivery_verified=True,jobs=jobs,tests=tests,matrix=v['verdicts'],strict_passed=v['strict_passed'],
    upstream=read(r/'before.git').splitlines()[::3],fresh_timing=False,
    original_numeric_exit=1,original_numeric_failures=['double/phase'],
    open=['phase RHS','original fixed-budget position','translated TGS and world FP32','finite-order SI and interleaved','F06 F07 F08','previously partial and divergent matrix rows','timing regressions'],
    environment='Linux x86_64 CPU',sdk_sha256=sha(r/'D6Adapter-FP64-SDK-Linux-x86_64.tar.gz'))
with tempfile.TemporaryDirectory(dir=w) as tmp:
    t=Path(tmp)
    def include(name,source=None):
        f=source or r/name;d=t/name
        if d.exists():
            assert sha(d)==sha(f),name
            return
        assert f.is_file() and not f.is_symlink() and '..' not in Path(name).parts and not Path(name).is_absolute(),f
        d.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(f,d)
    for n in tests.keys()|v['sha256'].keys():include(n)
    for n in 'D6Adapter-FP64-SDK-Linux-x86_64.tar.gz start.time before.git after.git baseline.sha256 numeric.rc numeric.log measurement.json history/consumer.xml controls/orders.csv controls/boundary.csv loads/test.log loads-san/test.log four/frames.csv four/events.csv relink/commands.log relink/ctest.log relink/inventory.json matrix/summary.json fixtures/results.json public2/install.sha256'.split():include(n)
    for k in jobs:
        for ext in ('.rc','.log'):include(k+ext)
    for d in 'review frozen analysis boundary origins alternate clean baseline installed examples isolate reference large sanity evolution paired-routes relative-routes'.split():
        for f in (r/d).iterdir():
            if f.is_file() and f.suffix in ('.csv','.json','.xml','.log','.txt','.sha256','.patch'):include(str(f.relative_to(r)))
    for d in 'numeric source32 mixed64 host64 native'.split():
        for n in ('summary.json','double.csv','double.phase.csv','phase-deltas.csv','comparisons.csv'):include(d+'/'+n)
    for d in ('default','grid32','relative64'):
        for path in (r/d).glob('*-grid'):
            for n in ('grid.rc','summary.json','seeds.json','trials.csv'):include(str(path.relative_to(r)/n))
    for d in ('final','checked'):
        for n in ('ctest.log','install.sha256','oracle.log','corpus.log','replay_float.log','replay_double.log','ordered/observed.log','warm/observed.log','paired/observed.log','continuous/observed.log'):
            if (r/d/n).is_file():include(d+'/'+n)
    for f in (w/'final qualification/sdk/client').rglob('*'):
        if f.is_file():include(str(f.relative_to(w/'final qualification/sdk')),f)
    for n in ('REPORT.md','HANDOFF.md','GUIDE.md'):include(n,src/n)
    for n in src.iterdir():
        if n.is_file():include('delivery-precision-v2/'+n.name,n)
    for line in read(p12/'bundle.sha256').splitlines():
        h,n=line.split('  ',1)
        assert sha(p12/n)==h,n
        if (r/'perf12'/n).is_file():assert sha(r/'perf12'/n)==h,n
        include('perf12/'+n,p12/n)
    include('perf12/bundle.sha256',p12/'bundle.sha256')
    job([sys.executable,'-B',src/'source13.py',w,t])
    (t/'gate.json').write_text(json.dumps(gate,indent=2,ensure_ascii=False)+'\n')
    for n in ('REPORT.md','HANDOFF.md'):
        for path in re.findall(r'\]\(([^)]+)\)',read(t/n)):assert (t/path).exists(),path
    files=sorted(f.relative_to(t).as_posix() for f in t.rglob('*') if f.is_file())
    manifest=''.join(sha(t/n)+'  '+n+'\n' for n in files)
    (t/'bundle.sha256').write_text(manifest)
    job([sys.executable,'-B',src/'offline13.py',t])
    strict=sp.run([sys.executable,'-B',src/'offline13.py',t,'--strict'],stdout=sp.PIPE)
    assert strict.returncode==3 and b'remains OPEN' in strict.stdout
    if '--check' in sys.argv:print('PREVIEW PASS');sys.exit(0)
    with zipfile.ZipFile(t/'audit.zip','x',compression=zipfile.ZIP_DEFLATED,compresslevel=4) as z:
        for k in files:z.write(t/k,k)
        z.writestr('SHA256SUMS',manifest)
    for n in files+['bundle.sha256','audit.zip']:
        dst=r/n
        if dst.exists():
            assert sha(t/n)==sha(dst),n
            continue
        dst.parent.mkdir(parents=True,exist_ok=True)
        with dst.open('xb') as f:shutil.copyfileobj((t/n).open('rb'),f)
    job(['sha256sum','-c','--quiet','bundle.sha256'],cwd=r)
    print('SEALED',len(files),sha(r/'audit.zip'))
