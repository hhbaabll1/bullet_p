#!/usr/bin/env python3
"""Create the full private delivery from a finished, verified step13 run."""
import sys,hashlib,zipfile,json
from pathlib import Path
import re,xml.etree.ElementTree as ET
a=Path(__file__).resolve().parents[1]
tag=sys.argv[1]
if not __debug__ or not re.fullmatch('step13-[A-Za-z0-9_-]+',tag):
    raise SystemExit(2)
r=a/'results'/tag
w=a/'build'/tag
assert r.resolve()==r and w.resolve()==w
assert (r/'finished.txt').is_file()
for check in ('guard','after','final-guard'):
    assert 'Verification passed' in (r/(check+'.log')).read_text()
assert (r/'sdk/result.txt').read_text().startswith('PASS')
for m in ('float','double'):
    root=ET.parse(r/'sdk'/m/'results.xml').getroot()
    assert root.get('tests')=='11' and root.get('failures')=='0'
numerics=json.loads((r/'numeric/summary.json').read_text())
assert numerics['samples']==9216 and numerics['raw_differences']==0 and numerics['slices']==174
assert numerics['raw_rows']==459 and numerics['poses']==238
for m in ('float','double'):
    assert numerics['comparisons'][m+'/ext_pgs/sdk_pgs']['outside']==['upper','lower','limit_pair']
    assert not numerics['comparisons'][m+'/ext_tgs/sdk_tgs']['outside']
    assert not numerics['comparisons'][m+'/ext_erp1/sdk_pgs']['outside']
include=['CMakeLists.txt','.gitignore','README.md','docs/STEP02.md','docs/STEP03.md','docs/STEP04.md','docs/STEP05.md','docs/STEP06.md','docs/STEP07.md','docs/STEP08.md','docs/STEP09.md','docs/STEP10.md','docs/STEP11.md','docs/STEP12.md','docs/STEP13.md']
s={n:a/n for n in include}
for sub in ['cmake','include','src','examples','tests','tools','packaging']:
    for p in sorted((a/sub).rglob('*')):
        if p.is_file() and "__pycache__" not in p.parts:s[str(p.relative_to(a))]=p
assert 'tools/release.py' in s and 'packaging/smoke.sh' in s
files={'D6Adapter/'+k:v for k,v in s.items()}
for part in ('originals','sdk','numeric'):
 for p in (r/part).rglob('*'):
    if p.is_file(): files['evidence/'+str(p.relative_to(r))]=p
for name in ('numeric.log','final-guard.log'):
 files['evidence/'+name]=r/name
sdk_name='D6Adapter-1.9.0-linux-x86_64.tar.gz'
for name in (sdk_name,sdk_name+'.sha256'):
 files[name]=r/name
for name in ('source','sdk','float','double','float-rows','double-rows'):
 files['linux-x86_64/bin/numeric/'+name]=w/'numeric'/name
baseline='step01-20261215-122702-3tByYx'
files['D6Adapter/docs/STEP01.md']=a/'docs/STEP01.md'
for file in ('report.md','features.tsv','d6/tests.tsv','execution-plan.md'):
 files['D6Adapter/results/'+baseline+'/'+file]=a/'results'/baseline/file
for tag in ['prep','float','double','off-float','off-double','combined','sanitize']:
 for name in ('command.txt','configure.log','build.log','install.log','test.log','results.xml'):
    files['evidence/'+tag+'/'+name]=r/tag/name
 for name in ('compile_commands.json','D6Prep.map','row_equivalence.map','d6_example.map','host_only.map','failures.map','coupling.map','public_rows.map','response.map','pgs_example.map','native_pgs.map','tgs_observed.map','tgs_example.map','tgs_pairs.map','three_observed.map','three_example.map','three_replay.map','checkpoint_example.map','checkpoint.map','lifecycle.map','runtime_checkpoint.map','restore_coupling.map','warm.map','policy_host.map','complex_contacts.map','platform_ccd.map','rolling.map','articulation.map','articulation_example.map','equal_cost.map','endurance.map','limits_policy.map','reuse.map','advanced_example.map'):
    if (w/tag/name).exists():files['evidence/'+tag+'/'+name]=w/tag/name
for name in ['raw.log','pgs.log','tgs.log','three.log','state.log','advanced.log','complex.log','performance.log','consumer.log','started.txt','finished.txt','guard.log','after.log','audit.log']:
 files['evidence/'+name]=r/name
consumer=Path((r/'consumer.log').read_text().splitlines()[0].split('=',1)[1])
assert consumer.parent==r and consumer.is_dir()
perf=json.loads((r/'performance/summary.json').read_text())
assert perf['equal_error']['matched_host_points']==72
assert perf['source_matrix']['cells']==96 and (r/'performance/report.html').is_file()
for p in (r/'performance').rglob('*'):
 if p.is_file(): files['evidence/'+str(p.relative_to(r))]=p
for p in (w/'bench').iterdir():
 if p.is_file(): files['linux-x86_64/bin/bench/'+p.name]=p
for p in (r/'complex').rglob('*'):
 if p.is_file():files['evidence/'+str(p.relative_to(r))]=p
complex_run=json.loads((r/'complex/summary.json').read_text())
assert complex_run['original_independent']==5
assert all(len(complex_run[m])==6 for m in ('float','double'))
for p in (r/'advanced').iterdir():
 if p.is_file():files['evidence/advanced/'+p.name]=p
for exe in ('original_two_phase','policy_oracle'):
 files['linux-x86_64/bin/reference/'+exe]=w/exe
for p in (r/'state').rglob('*'):
 if p.is_file():files['evidence/'+str(p.relative_to(r))]=p
for p in (r/'three').iterdir():
 if p.is_file():files['evidence/three/'+p.name]=p
for p in (r/'tgs').iterdir():
 if p.is_file():files['evidence/tgs/'+p.name]=p
for p in (r/'pgs').iterdir():
 if p.is_file():files['evidence/pgs/'+p.name]=p
for p in (r/'rows').iterdir():
 if p.is_file():files['evidence/rows/'+p.name]=p
for m in ('float','double'):
 for ext in ('.log','.command'):
    name=m+ext
    files['evidence/'+consumer.name+'/'+name]=consumer/name
    files['evidence/'+consumer.name+'/pgs-'+name]=consumer/('pgs-'+name)
    files['evidence/'+consumer.name+'/tgs-'+name]=consumer/('tgs-'+name)
    files['evidence/'+consumer.name+'/three-'+name]=consumer/('three-'+name)
    files['evidence/'+consumer.name+'/checkpoint-'+name]=consumer/('checkpoint-'+name)
    files['evidence/'+consumer.name+'/advanced-'+name]=consumer/('advanced-'+name)
    files['evidence/'+consumer.name+'/articulation-'+name]=consumer/('articulation-'+name)
 assert (consumer/('pgs-'+m+'.log')).read_bytes()==(r/'audit'/(m+'-pgs.log')).read_bytes()
 assert (consumer/('tgs-'+m+'.log')).read_bytes()==(r/'audit'/(m+'-tgs.log')).read_bytes()
 assert (consumer/('three-'+m+'.log')).read_bytes()==(r/'audit'/(m+'-three.log')).read_bytes()
 assert (consumer/('checkpoint-'+m+'.log')).read_bytes()==(r/'audit'/(m+'-checkpoint.log')).read_bytes()
 assert (consumer/('advanced-'+m+'.log')).read_bytes()==(r/'audit'/(m+'-advanced.log')).read_bytes()
 assert (consumer/('articulation-'+m+'.log')).read_bytes()==(r/'audit'/(m+'-articulation.log')).read_bytes()
 files['linux-x86_64/bin/'+m+'/pgs-installed']=consumer/('pgs-'+m)
 files['linux-x86_64/bin/'+m+'/tgs-installed']=consumer/('tgs-'+m)
 files['linux-x86_64/bin/'+m+'/three-installed']=consumer/('three-'+m)
 files['linux-x86_64/bin/'+m+'/checkpoint-installed']=consumer/('checkpoint-'+m)
 files['linux-x86_64/bin/'+m+'/advanced-installed']=consumer/('advanced-'+m)
 files['linux-x86_64/bin/'+m+'/articulation-installed']=consumer/('articulation-'+m)
 files['linux-x86_64/bin/'+m+'/installed']=consumer/m
for p in (r/'audit').iterdir():
 if p.is_file():files['evidence/audit/'+p.name]=p
for p in (w/'install/prep/share').rglob('*'):
 if p.is_file():files['linux-x86_64/'+str(p.relative_to(w/'install/prep'))]=p
files['linux-x86_64/lib/libD6Prep.so.1.0.0']=w/'install/prep/lib/libD6Prep.so.1.0.0'
for m in ('float','double'):
 files['linux-x86_64/lib/'+m+'/libD6Adapter.a']=w/'install'/m/'lib/d6adapter'/m/'libD6Adapter.a'
 for name in ['d6_example','host_only','pgs_example','native_pgs','tgs_observed','tgs_pairs','tgs_example','three_observed','three_replay','three_example','lifecycle','coupling','response','public_rows','checkpoint','checkpoint_example','runtime_checkpoint','restore_coupling','warm','policy_host','advanced_example','reuse','complex_contacts','platform_ccd','rolling','articulation','articulation_example','equal_cost','endurance','limits_policy']:files['linux-x86_64/bin/'+m+'/'+name]=w/m/name
# Include each remaining top-level test and fixture from the fresh build dirs.
# Exclude shared provider links. Applications load the installed copy only.
for build in ('prep','float','double'):
    for path in sorted((w/build).iterdir()):
        if not path.is_file() or path.is_symlink() or path.name.startswith('libD6Prep'): continue
        with path.open('rb') as stream:
            if stream.read(4)==b'\x7fELF':
                files['linux-x86_64/bin/'+build+'/'+path.name]=path
    required=('c_contract','direct_rows') if build=='prep' else ('parameters','response','public_rows','ownership','frames','joint_rows')
    for exe in required:
        assert 'linux-x86_64/bin/'+build+'/'+exe in files,exe
def sha(p):
 with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
summary=json.load(open(r/'audit/summary.json'));assert summary['provider_sha256']==sha(files['linux-x86_64/lib/libD6Prep.so.1.0.0'])
assert summary['total']==230
advanced=json.load(open(r/'advanced/summary.json'))
assert advanced['oracle']==336 and advanced['comparison_cells']==224
print(advanced)
state=json.load(open(r/'state/summary.json'))
for m in ['float','double']:
 v=state[m]
 assert v['replay_steps']==384 and v['rollbacks']==8 and v['malformed_rejected']==9 and v['wrong_precision_rejected']
tgs=json.load(open(r/'tgs/summary.json'))
for m in ('float','double'):
 v=tgs[m]
 assert v['routes']==36 and v['observed']==v['stock']==4820
 assert v['totals']==dict(actual1D=28208,manifolds=520,normals=520,tangents=1040,bulletJointRows=0,bulletContactRows=0,interleaved=0,sceneFallbackPairs=0,solveGroups=0,siJointInputs=0,siManifoldInputs=0)
three=json.load(open(r/'three/summary.json'))
for m in ('float','double'):
 v=three[m]
 assert v['observed']==v['stock']==4416 and v['siSweeps']==44192 and v['switches']==192
 assert v['routes']['A']==dict(steps=2208,siRows=13248,tgsRows=13248,overlap=22064)
 assert v['routes']['B']==dict(steps=2208,siRows=9936,tgsRows=16560,overlap=22064)
rows=json.loads((r/'rows/summary.json').read_text())
assert rows['raw_sha256']==sha(r/'rows/original.tsv')==sha(r/'rows/external.tsv')
assert rows['differences']==0 and rows['inputs']==7696
print('rows',rows['rows'],rows['field_checks'],rows['raw_sha256'])
(r/'source.sha256').write_text(''.join(f'{sha(p)}  {k}\n' for k,p in sorted(s.items())))
files['evidence/source.sha256']=r/'source.sha256'
z=r/'D6Adapter-step13.zip'
assert sha(r/sdk_name)==(r/(sdk_name+'.sha256')).read_text().split()[0]
for name,p in files.items():
 assert p.is_file() and not Path(name).is_absolute() and '..' not in Path(name).parts,name
with zipfile.ZipFile(z,'x',zipfile.ZIP_DEFLATED,compresslevel=6) as out:
 for name,p in sorted(files.items()):out.write(p,name)
 out.writestr('SHA256SUMS',''.join(f'{sha(p)}  {k}\n' for k,p in sorted(files.items())))
print('source',len(s),'items',len(files),'zip',z.stat().st_size,sha(z))
(r/'D6Adapter-step13.zip.sha256').write_text(sha(z)+'  '+z.name+'\n')
