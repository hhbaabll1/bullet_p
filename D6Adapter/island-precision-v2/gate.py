#!/usr/bin/env python3
"""Offline measurement, no solver imports, no tolerance changes or reference-dependent execution."""
from pathlib import Path
from collections import Counter
import csv,io,hashlib,sys,json,argparse
if not __debug__:raise RuntimeError('enable assertions')
cli=argparse.ArgumentParser()
cli.add_argument('results',type=Path)
cli.add_argument('--emit',action='store_true')
args=cli.parse_args()
root=args.results.resolve()
r=root/'accepted'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def check(p,*keys):
    s=p.read_text('utf8')
    for key in keys:assert key in s,(p,key)
def rows(p):
    with p.open(newline='',encoding='utf8') as f:return list(csv.DictReader(f))
def raw(p):
    with p.open(newline='',encoding='utf8') as f:return list(csv.reader(f))
def js(p):return json.loads(p.read_text('utf8'))
if (root/'SHA256SUMS').exists():
    seen=set()
    for l in (root/'SHA256SUMS').read_text().splitlines():
        assert l[64:68]=='  ./'
        p=l[68:]
        assert (root/p).resolve().is_relative_to(root) and p not in seen and sha(root/p)==l[:64],p
        seen.add(p)
    assert seen=={p.relative_to(root).as_posix() for p in root.rglob('*') if p.is_file()}-{'SHA256SUMS'}
review=root/'review'
if args.emit:review.mkdir(exist_ok=True)
def save(n,b):
    p=review/n
    if args.emit and not p.exists():
        with p.open('xb') as f:f.write(b)
    assert b==p.read_bytes(),n
def table(n,mat):
    s=io.StringIO(newline='')
    csv.writer(s,lineterminator='\n').writerows(mat)
    save(n,s.getvalue().encode('utf-8-sig'))
for p in ['before.log','after.log']:check(root/p,'ADAPTER RETAINED PASS','bullet_p MATCH','D6 MATCH')
check(root/'package.log','100% tests passed out of 5','relocated examples match')
archive=root/'D6Adapter-Island22.2-linux-x86_64.tar.gz'
check(root/'package.log',sha(archive))
import tarfile
with tarfile.open(archive,mode='r:gz') as bundle:
    checkedlib=bundle.extractfile('D6Adapter-Island22.2/release/install/lib/libD6BuildHost_double.a').read()
    assert hashlib.sha256(checkedlib).hexdigest()==js(r/'build-release/changes.json')['candidate']
check(r/'suite.log','Old modes identical')
check(r/'relink/ctest.log','100% tests passed out of 184')
assert len((r/'relink/commands.log').read_text().splitlines())==174
check(r/'retests/four.log','FOUR PASS pairs=917 negatives=605')
check(r/'retests/params.log','100% tests passed out of 9')
for n,h in [('frames','77e864144a15225621a78898387609dc15ec90219e0d0828b176b09999f7dc77'),('events','d860a29983690a7fdf4ca6c62f770d0a384c0729f93512bff0bb035eb48e5e25')]:
    assert sha(r/'four'/(n+'.csv'))==h
for k in ('release','san'):
    check(r/('tests-'+k+'.log'),'width=8 trials=36 accepted_steps=3282 rejected=18','width=4 trials=3 accepted_steps=3 rejected=3','PEER PASS 12 pairs','PAIRED PASS 96 worlds','SPIN PASS 192 free and 64 driven frames')
    check(r/('retests/'+k+'.log'),'100% tests passed out of 40','40 observations MATCH')
    assert len(list((r/k).glob('*.csv')))==40
    check(r/('example-'+k+'.log'),'ISLAND PASS 18 paths 9240 substeps 36 denials')
    change=js(r/('build-'+k+'/changes.json'))
    assert sorted(change['files'])==['include/d6z/host.h','lib/libD6BuildHost_double.a']
    assert change['original']!=change['candidate']
for p in [*(r/'tests-release').glob('*.csv'),*(r/'example-release').glob('*.csv'),*(r/'release').glob('*.csv')]:
    assert sha(p)==sha(r/p.parent.name.replace('release','san')/p.name)
check(root/'retest.log','release 22.1 unchanged','san 22.1 unchanged','22.1 phase results identical','existing clients and four routes passed')
for a in rows(r/'example-release/island_double.csv'):
    assert float(a['impulse'])>0 and int(a['cache_hits'])>0
    assert float(a['endpoint_dx_at_512'])==(0 if a['mode']=='4' else float(a['untouched_dx']))
import gzip,math
if sys.byteorder!='little':raise SystemExit('requires little-endian host')
g=r/'island32/source32-grid'
cfg=js(g/'summary.json')
assert cfg['accepted'] and cfg['grid_passed']==96 and cfg['reference_frame_checks']==3920 and not cfg['seed_mismatch_indices']
assert cfg['tolerances']==dict(max_position=1e-5,dangle=1e-5,dv=1e-4,domega=1e-4,dimpulse=2e-5)
cases=rows(g/'trials.csv')
assert len(cases)==98
assert [t['joints'] for t in cases[96:]]==['1','256']
import itertools
assert set((t['topology'],t['joints'],t['scaled'],t['preprocessing'],t['mode']) for t in cases[:96])==set(itertools.product(['chain','islands'],['8','32','128'],['0','1'],['legacy','improved-slerp'],['plain','observe','warm','restart']))
policies=['default/host64','default/mixed64','default/source32','grid32/host64','grid32/mixed64','relative64/host64','relative64/mixed64','island32/source32']
summary=[['spatial','rows','pass_96','x_equal_96','xyz_equal_96','max_grid_m','n1_m','n256_m','max_angle_rad','max_linear','max_angular','max_impulse']]
old={}
for label in policies:
    p=r/(label+'-grid')
    if p!=g:check(root/'legacy.log',label.replace('/',' ')+'-grid byte-identical')
    d=rows(p/'trials.csv')
    assert len(d)==98 and all(t['seed_match']=='1' and t['original_sha']==c['original_sha'] for t,c in zip(d,cases))
    n=sum(t['physical']=='1' for t in d[:96])
    assert n==(56 if label in (policies[0],policies[1],policies[5],policies[6]) else 96)
    old[label]=d
    def peak(key):return max(float(t[key]) for t in d)
    summary.append([*label.split('/'),n,sum(float(t['dx'])==0 for t in d[:96]),sum(float(t['max_position'])==0 for t in d[:96]),
        max(float(t['max_position']) for t in d[:96]),*[float(t['max_position']) for t in d[96:]],*[peak(k) for k in ['dangle','dv','domega','dimpulse']]])
table('policies.csv',summary)
with gzip.open(g/'frames.csv.gz','rt',newline='') as f:
    frames={(int(x['index']),x['engine'],int(x['frame'])):x for x in csv.DictReader(f)}
assert len(frames)==7840
stats=[['case','topology','joints','mode','scaled','prep','previous_host_m','previous_mixed_m','source32_m','new_m','dynamic_xyz','velocities','impulses','quaternion_component_max','angle_rad']]
positions=0
for i,c in enumerate(cases):
    assert c['index']==str(i) and c['physical']=='1'
    assert all(float(c[k])==0 for k in ('max_position','dx','dy','dz','dv','domega','dimpulse'))
    n=int(c['joints']);stride=25*n+13
    def read(name,key):
        p=r/'raw'/(name+str(i)+'.bin')
        assert sha(p)==c[key] and p.stat().st_size==40*8*stride
        return memoryview(p.read_bytes()).cast('d')
    a,b=read('reference','original_sha'),read('test','native_sha')
    assert all(map(math.isfinite,a)) and all(map(math.isfinite,b))
    dq=0
    for frame in range(40):
        start=frame*stride
        x,y=[frames[i,name,frame+1] for name in ('direct','native')]
        assert all(x[k]==y[k] for k in ['ready','pseeds','vseeds','nonzero'])
        for v,rec in ((a,x),(b,y)):
            assert hashlib.sha256(v[start:start+stride]).hexdigest()==rec['state_sha256']
        for j in range(n+1):
            u=start+j*13
            assert a[u:u+9]==b[u:u+9],(i,frame,j)
            dq=max(dq,max(abs(a[u+k]-b[u+k]) for k in range(9,13)))
        k=start+13*(n+1)
        assert a[k:start+stride]==b[k:start+stride]
    positions+=n*120
    stats.append([i,c['topology'],n,c['mode'],c['scaled'],c['preprocessing'],*[old[v][i]['max_position'] for v in policies[:3]],0,n*120,n*240,n*480,dq,c['dangle']])
assert positions==675960
table('trajectories.csv',stats)
seeds=js(g/'seeds.json')
assert (seeds['position'],seeds['velocity'],seeds['joint_frames'])==(689130,314496,171560)
xrows=[['policy','group','cases','position','relative','anchor_world','anchor_local','speed','omega','angle','anchor_speed','p_impulse','v_impulse','integral']]
for name in ('island32-source32','relative64-host64','relative64-mixed64'):
    d=rows(r/'extended'/(name+'.csv'))
    for kind,count in [('original',192),('isolated',80),('translation',0 if name.startswith('island') else 544)]:
        group=[v for v in d if v['comparison']==kind]
        assert len(group)==count
        if not count:continue
        maxima={k:max(float(v[k]) for v in group) for k in xrows[0][3:]}
        if kind=='isolated':assert all(value==0 for k,value in maxima.items() if k!='integral')
        if kind=='translation':assert max(maxima.values())<1e-8
        if kind=='original' and name.startswith('island'):
            assert all(maxima[k]==0 for k in ('position','relative','speed','omega','p_impulse','v_impulse'))
            assert all(int(v['seed_frames'])==0 for v in group)
            assert maxima['angle']<1e-5 and maxima['anchor_world']<1e-8
        xrows.append([name,kind,count,*maxima.values()])
table('extended.csv',xrows)
ext=rows(r/'long/trials.csv')
assert len(ext)==12 and len(set(c['case'] for c in ext))==12
for c in ext:
    assert c['prefix']=='exact' and c['frames']=='320'
    assert all(float(c[k])==0 for k in ('max_xyz','max_linear','max_angular','max_impulse','seed_mismatch'))
q=sum(int(c['dynamic_positions']) for c in ext)
orient=rows(r/'orientation.csv')
assert [int(c['index']) for c in orient]==list(range(98))
assert all(c['same_host_trace']=='1' and int(c['same_readout_unequal'])==0 for c in orient)
assert sum(int(c['raw_quat_unequal']) for c in orient)==878748
assert sum(int(c['bodies'])*int(c['frames'])*4 for c in orient)==916960
result=dict(status='PASS_ISLAND32_FROZEN_DOUBLE_HOST',worlds=98,frames=3920,positions=positions,
    source_coordinates='FP32',default_matches_source=False,extended=192,isolated=80,
    long_worlds=len(ext),long_positions=q,position_max=0,orientation_angle_max=cfg['maxima']['dangle'],
    release_lib=js(r/'build-release/changes.json')['candidate'],archive=sha(archive))
save('summary.json',(json.dumps(result,indent=2)+'\n').encode())
print('PASS direct FP32 / double host ISLAND32 96+2, exact XYZ',positions,'exact linear and angular',positions*2,'impulses',positions*4,'extended 192 isolated 80 long',q)
print('PASS 7 unchanged policies / 22.1 / 184 clients / 40+40 / 917+605 / 5 SDK examples')
