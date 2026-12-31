"""Archive the acceptance evidence for this run. Original failures remain visible."""
from pathlib import Path
import subprocess as sp,sys,json,hashlib,zipfile,shutil,csv
root=Path(sys.argv[1]).resolve()
v=root/'verified'
src=Path(__file__).resolve().parent
assert __debug__
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def run(p,*args):sp.run(args,cwd=p,check=True)
for name in ['before','after','v4','v4san','v4validate']:
    assert (root/(name+'.rc')).read_text().strip()=='0',name
assert (root/'before.git').read_bytes()==(root/'after.git').read_bytes()
for stage in ['src-v4','src-packtest']:
    for line in (root/stage/'SOURCE.sha256').read_text().splitlines():
        h,n=line.split('  ',1)
        if stage=='src-v4' and n=='sdk.py':continue  # later packaging fix only
        assert sha(src/n)==h,n
run(src,'sha256sum','--quiet','-c','SOURCE.sha256')
for profile in [v,v/'public2']:
    run(profile,'sha256sum','--quiet','-c',str(v/'baseline.sha256'))
    assert (profile/'numeric.rc').read_text().strip()=='1'
summary=json.loads((v/'numeric/summary.json').read_text())
assert summary['unexpected']==['double/phase'] and not any(summary['raw_differences'].values())
bad=[x for x in csv.DictReader((v/'numeric/phase-deltas.csv').open()) if not int(x['inside'])]
assert len(bad)==53 and sum(r['field']=='position_rhs' for r in bad)==26
assert all(r['precision']=='double' for r in bad)
matrix=json.loads((v/'matrix/summary.json').read_text())
assert matrix['matched']==196 and not matrix['failures']
for k in ['checked','final']:
    x=v/k
    assert '100% tests passed out of 154' in (x/'ctest.log').read_text()
    xml=(x/'results.xml').read_text()
    assert xml.count('CONTRACT PASS width=')==2 and xml.count('foreign width rejected route=')==8
    for f in ['oracle.log','corpus.log','replay_float.log','replay_double.log']:
        assert 'differences=0' in (x/f).read_text()
    for f in ['host.h','Joint.fields','Batch.fields']:
        assert sha(x/f)==sha(v/'final'/f)
for p in ['float','double']:
    assert 'PASS V1 tests=55' in (v/'final'/('v1-'+p+'.log')).read_text()
for k in ['tree','public2']:
    assert '100% tests passed out of 50' in (v/(k+'.tests.log')).read_text()
sdk=v/'D6Adapter-precision-Linux-x86_64.tar.gz'
gate=dict(scope='external numeric boundary v2',boundary_regression=True,full_source_numerical_equivalence=False,
    original_numeric_exit=1,unexpected=summary['unexpected'],phase_outliers=len(bad),
    rows=summary['raw_differences'],normal=154,sanitized=154,v1_per_width=55,
    installed_clients_per_profile=50,baseline_artifacts_per_profile=16,
    matched_traces=matrix['matched'],frames=matrix['frames'],sdk_sha256=sha(sdk),
    source_manifest_sha256=sha(src/'SOURCE.sha256'),before_after='identical')
(v/'gate.json').write_text(json.dumps(gate,indent=2)+'\n')
paths={}
def add(p,n=None):
    assert p.is_file(),p
    paths[n or str(p.relative_to(v))]=p
for p in src.rglob('*'):
    if p.is_file():add(p,'precision-v2/'+str(p.relative_to(src)))
for n in ['REPORT.md','HANDOFF.md']:
    shutil.copyfile(src/n,v/n)
    add(v/n)
for n in ['before.git','after.git','before.log','after.log','v4.log','v4san.log','v4.rc','v4san.rc','v4validate.rc']:
    add(root/n,'audit/'+n)
for k in ['checked','final']:
    for n in ['ctest.log','results.xml','commands.log','build.log','configure.log','oracle.log','corpus.log','replay_double.log','replay_float.log','precision.patch','host.h','Batch.fields','Joint.fields','pairs.sha256','numeric/check.log']:
        add(v/k/n)
for n in ['final/v1-float.log','final/v1-double.log','final/install.sha256','final/consumer.log','tree.tests.log','public2.tests.log','tree.xml','public2.xml','consumer.log','package.log','public2.log','public2/install.sha256','public2/numeric.rc','public2/numeric.log','matrix.log','baseline.log','baseline.sha256','numeric.log','numeric.rc','gate.json']:
    add(v/n)
for n in (v/'matrix').iterdir():add(n)
for ln in (v/'baseline.sha256').read_text().splitlines():
    n=ln.split('  ',1)[1]
    add(v/n)
    add(v/'public2'/n)
add(sdk)
manifest=''.join(sha(p)+'  '+n+'\n' for n,p in sorted(paths.items()))
(v/'bundle.sha256').write_text(manifest)
with zipfile.ZipFile(root/'audit.zip','x',compression=zipfile.ZIP_DEFLATED,compresslevel=4,strict_timestamps=False) as z:
    for n,p in paths.items():z.write(p,n)
    z.writestr('SHA256SUMS',manifest)
print(json.dumps(gate,indent=2))
print('ZIP',len(paths),sha(root/'audit.zip'))
