"""Report preparation accuracy separately from FP32 trajectory equality."""
from pathlib import Path
import sys,subprocess as sp,zipfile,csv,json,hashlib,shutil,re
if not __debug__:raise RuntimeError('assertions disabled')
s=Path(__file__).resolve().parent
w,r=map(lambda a:Path(a).resolve(),sys.argv[1:])
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def text(p):return (r/p).read_text()
def rows(name):
    with (r/name).open(newline='') as f:return list(csv.DictReader(f))
def verify(d,f):
    sp.run(['sha256sum','-c','--quiet',f],cwd=d,check=True)
def jsonfile(n):return json.loads(text(n))
verify(s,'SOURCE.sha256')
for key in ['before','after','compat','final','checked','phase','sdk']:
    assert int(text(key+'.rc'))==0
assert sha(r/'before.git')==sha(r/'after.git')
for key in ['final','public2']:
    verify(w/key/'install',r/key/'install.sha256')
for key in ['src-build','src-numeric','src-sdk']:
    if (r/key).exists():verify(s,r/key/'SOURCE.sha256')
for key in ['final','checked']:
    assert '100% tests passed out of 159' in text(key+'/ctest.log')
    log=(w/key/'Testing/Temporary/LastTest.log').read_text()
    items=[line for line in log.splitlines() if line.startswith(('positive ','negative ','FP5 ','EVALUATE PASS','ORDINARY TINY','PAIR mode=','REROUTE PASS'))]
    assert sum(line.startswith('positive ') for line in items)>=38
    for mark in ['EVALUATE PASS width=8 accepted=38 rejected=20 fields=304','FP5 ROUTES PASS width=8','FP5 ROUTES PASS width=4','FP5 LIFE PASS','ORDINARY TINY PASS']:
        assert mark in log
    (r/key/'effective/live.log').write_text('\n'.join(items)+'\n')
    assert (s/'host.h').read_bytes()==(r/key/'effective/host.h').read_bytes()
    for n in ['oracle','corpus','replay_float','replay_double']:
        assert 'differences=0' in text(key+'/'+n+'.log')
for k in ['float','double']:assert 'PASS V1 tests=55' in text('final/v1-'+k+'.log')
for profile in ['tree','public2']:
    assert '100% tests passed out of 57' in text('fp5-'+profile+'.tests.log')
    assert 'ROTATED AND TGS PASS' in text('fp5-'+profile+'.xml')
for p in [r,r/'public2']:verify(p,r/'baseline.sha256')
assert jsonfile('matrix/summary.json')['matched']==196
old=jsonfile('numeric/summary.json')
new=jsonfile('native/summary.json')
grid=jsonfile('native_matrix/summary.json')
region=rows('native_matrix/trials.csv')
assert len(region)==98
def key(t):return (t['case'],int(t['frame']),int(t['row']),t['field'])
sets=[]
for mode in ['numeric','native']:
    series=rows(mode+'/phase-deltas.csv')
    sample={key(x):x for x in series if x['precision']=='double'}
    assert len(sample)==2688
    sets.append(sample)
a,b=sets
assert a.keys()==b.keys()
assert all(a[k]['source']==b[k]['source'] and a[k]['tolerance']==b[k]['tolerance'] for k in a)
assert new['raw_differences']=={'float':0,'double':0}
delta=[]
for k in sorted(a):
    legacy,wide=a[k],b[k]
    if legacy['inside']=='1' and wide['inside']=='1':continue
    status='both' if legacy['inside']==wide['inside'] else ('added' if legacy['inside']=='1' else 'cleared')
    delta.append(list(k)+[legacy['source'],legacy['v2'],wide['v2'],legacy['tolerance'],status])
with (r/'changes.csv').open('w',newline='') as f:
    o=csv.writer(f);o.writerow(['case','frame','row','field','source','compat','native','tolerance','status']);o.writerows(delta)
for p in ('native','numeric'):
    assert int(text('numeric.rc' if p=='numeric' else p+'/numeric.rc'))==int(bool(jsonfile(p+'/summary.json')['unexpected']))
assert int(text('native_matrix.rc'))==int(not grid['accepted'])
t=r/'D6Adapter-effective-Linux-x86_64.tar.gz'
gate=dict(scope='D6Adapter external preparation',preparation_regression=True,
          strict_original_trajectory=not new['unexpected'] and grid['accepted'],
          normal=159,sanitized=159,v1_per_width=55,relocated_per_profile=57,
          compat_traces=196,compat_frames=7840,extended_reference_fields=304,
          compat=old['phase']['double'],native=new['phase']['double'],
          phase_change={label:sum(rec[-1]==label for rec in delta) for label in ('added','cleared','both')},
          unexpected=new['unexpected'],grid_passed=grid['grid_passed'],native_matrix_accepted=grid['accepted'],
          changed_grid_membership=[i for i,x in enumerate(region[:96]) if bool(int(x['legacy_first_off']))!=bool(int(x['first_off']))],
          max_position_256=float(region[-1]['dx']),seed_drift=sum(not int(x['seed_match']) for x in region),
          sdk_sha256=sha(t),source_manifest_sha256=sha(s/'SOURCE.sha256'),baseline='unchanged')
(r/'gate.json').write_text(json.dumps(gate,indent=2)+'\n')
files={}
def add(p,n=None):
    assert p.is_file(),str(p)
    files[n or str(p.relative_to(r))]=p
for p in s.rglob('*'):
    if p.is_file():add(p,'response-v2/'+str(p.relative_to(s)))
for name in ('HANDOFF.md','REPORT.md'):
    shutil.copyfile(s/name,r/name);add(r/name)
for key in ('final','checked'):
    for name in ('ctest.log','build.log','configure.log','commands.log','results.xml','effective/effective.patch','effective/live.log','effective/host.h','oracle.log','corpus.log','replay_float.log','replay_double.log','precision.patch'):
        add(r/key/name)
for key in ('tree','public2'):
    for ext in ('tests.log','xml'):add(r/('fp5-'+key+'.'+ext))
for name in ('before.log','after.log','before.git','after.git','gate.json','changes.csv','final/v1-float.log','final/v1-double.log','final/install.sha256','final/consumer.log','public2/install.sha256','public2/numeric.rc','public2/numeric.log','public2.log','native_matrix.rc','numeric.log','numeric.rc','baseline.log','baseline.sha256','sdk.log','phase.log','matrix.log','nativegrid.log'):
    add(r/name)
for ln in text('baseline.sha256').splitlines():
    name=ln.split('  ',1)[1]
    add(r/name);add(r/'public2'/name)
for name in ('matrix','native','native_matrix'):
    for p in (r/name).iterdir():
        if p.is_file():add(p)
add(t)
manifest=''.join(sha(p)+'  '+n+'\n' for n,p in sorted(files.items()))
(r/'bundle.sha256').write_text(manifest)
with zipfile.ZipFile(r/'audit.zip','x',compression=zipfile.ZIP_DEFLATED,compresslevel=4,strict_timestamps=False) as z:
    for name,p in sorted(files.items()):z.write(p,name)
    z.writestr('SHA256SUMS',manifest)
print('ZIP',len(files),sha(r/'audit.zip'),gate['phase_change'],gate['strict_original_trajectory'])
