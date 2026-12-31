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
check(root/'package.log','100% tests passed out of 4','relocated examples match')
archive=root/'D6Adapter-RHS22.1-linux-x86_64.tar.gz'
check(root/'package.log',sha(archive))
import tarfile
with tarfile.open(archive,mode='r:gz') as bundle:
    checkedlib=bundle.extractfile('D6Adapter-RHS22.1/release/install/lib/libD6BuildHost_double.a').read()
    assert hashlib.sha256(checkedlib).hexdigest()==js(r/'build-release/changes.json')['candidate']
check(r/'suite.log','Old modes identical')
check(r/'relink/ctest.log','100% tests passed out of 184')
assert len((r/'relink/commands.log').read_text().splitlines())==174
check(r/'retests/four.log','FOUR PASS pairs=917 negatives=605')
check(r/'retests/params.log','100% tests passed out of 9')
for n,h in [('frames','77e864144a15225621a78898387609dc15ec90219e0d0828b176b09999f7dc77'),('events','d860a29983690a7fdf4ca6c62f770d0a384c0729f93512bff0bb035eb48e5e25')]:
    assert sha(r/'four'/(n+'.csv'))==h
for k in ('release','san'):
    check(r/('tests-'+k+'.log'),'width=8 trials=36 accepted_steps=3282 rejected=18','width=4 trials=3 accepted_steps=3 rejected=3','PEER PASS 12 pairs','PAIRED PASS 96 worlds')
    check(r/('retests/'+k+'.log'),'100% tests passed out of 40','40 observations MATCH')
    assert len(list((r/k).glob('*.csv')))==40
    change=js(r/('build-'+k+'/changes.json'))
    assert sorted(change['files'])==['include/d6x/host.hpp','include/d6z/host.h','lib/libD6BuildHost_double.a']
    assert change['original']!=change['candidate']
for p in [*(r/'tests-release').glob('*.csv'),*(r/'release').glob('*.csv')]:
    assert sha(p)==sha(r/p.parent.name.replace('release','san')/p.name)
q=r/'tests-release'
free=rows(q/'free_double.csv')
assert len(free)==36 and len(rows(q/'free_float.csv'))==3
free=[t for t in free if t['case']=='analytic']
assert len(free)==6 and all(int(t['steps'])==512 for t in free)
errors={k:max(float(t[k]) for t in free) for k in ('max_loaded_free_dx','max_drift_dx','max_free_dv')}
assert max(errors.values())<2e-10
peers=rows(q/'peer_double.csv')
assert len(peers)==24 and all(min(float(x['d6_impulse']),float(x['native_force']))>0 for x in peers)

spin=rows(q/'spin_double.csv')
assert len(spin)==256 and sum(t['drive']=='1' for t in spin)==64
for k in ('release','san'):check(r/('spin-'+k+'.log'),'SPIN PASS 192 free and 64 driven frames')
fields=['position_rhs','velocity_rhs','position_total','velocity_total','lower','upper']
def phase(p):
    lines=raw(p)
    d={tuple(row[:3]):list(map(float,row[3:])) for row in lines}
    assert len(lines)==len(d)==448 and all(len(a)==6 for a in d.values())
    return d
baseline=r/'suite/rhs32/source.phase.csv'
assert sha(baseline)=='9d5ae754b85f7b9cb09007640fb0d57d53c11d6e8882558db783375c45f263bc'
orig=phase(baseline)
stats={}
curves=[['policy','row_field','values','equal','outside','max_abs']]
causes=[['policy','case','frame','row','field','original','previous','candidate','tolerance']]
target=phase(r/'suite/rhs32/double.phase.csv')
assert target==orig
for profile,expected in [('native',(27,23)),('mixed64',(26,27)),('host64',(27,23)),('source32',(0,0)),('rhs32',(0,0))]:
    d=r/'suite'/profile
    assert sha(d/'source.phase.csv')==sha(baseline)
    state=js(d/'summary.json')
    assert state['samples']==15360 and not any(state['raw_differences'].values())
    actual=phase(d/'double.phase.csv')
    assert orig.keys()==actual.keys()
    vec={}
    for i,name in enumerate(fields):
        outside=equal=0
        maximum=0.
        for key,ref in orig.items():
            x,y=ref[i],actual[key][i]
            tol=2e-5*abs(x)+1e-32 if i<2 else 2e-5 if i<4 else 0.
            delta=abs(x-y)
            assert delta>=0 and delta<float('inf')
            equal+=int(x==y)
            maximum=max(delta,maximum)
            if delta>tol:
                outside+=1
                assert key[0] in ('lock_x_pair','limit_pair') and key[2]=='0'
                causes.append([profile,*key,name,x,y,target[key][i],tol])
        assert outside==state['phase']['double']['outside'][name]
        vec[name]=outside
        curves.append([profile,name,len(orig),equal,outside,maximum])
    assert list(vec.values())==[*expected,0,0,0,0]
    stats[profile]=vec
table('fields.csv',curves)
table('resolved.csv',causes)
assert len(causes)==1+50+53+50
d=r/'suite/rhs32'
assert not js(d/'summary.json')['unexpected']
assert sha(d/'double.csv')==sha(d/'captured.csv') and sha(d/'double.phase.csv')==sha(d/'captured.phase.csv')
assert (d/'numeric.rc').read_text().strip()=='0'
ops=js(d/'ops.json')
assert ops['samples']==2240 and not any(ops['different'].values()) and not ops['first']
reference=root/'reference.ops.csv'
assert sha(reference)=='6dc7b454fa8387e026161a455e9532ee23ff1a0b7d8e44364fa7f36016db88d3'
base=rows(reference)
live=rows(d/'ops.csv')
assert len(base)==len(live)==2240
for x,y in zip(base,live):
    for k in ['case','frame','seq','row']:assert x[k]==y[k],(k,x[k],y[k])
    for k in ops['different']:assert float(x[k])==float(y[k]),k
paired=rows(q/'paired_double.csv')
matched=0
assert len(paired)==2880
def index(t):return tuple(t[k] for k in ('case','axis','sign','restart','batch','frame','row'))
def values(t):return list(map(float,[t[k] for k in [*fields,'xa','xb']]))
previous={index(t):values(t) for t in paired if t['legacy']=='1'}
assert len(previous)==1440
for t in paired:
    if t['legacy']=='0':
        assert values(t)==previous[index(t)]
        if t['restart']=='0':
            assert values(t)[:6]==orig[t['case'],t['frame'],t['row']]
            matched+=1
assert matched==720
# Separate closed-form test for the two real-valued model trajectories.
# Masses 2,1. Limit engages after 8 dt. Perfect sticking gives v=1/3.
analytic=[['policy','case','max_position_error_m','max_velocity_error_m_s']]
for mode in ('rhs32','source32','mixed64','host64'):
    a=raw(r/'suite'/mode/'double.csv')
    for case in ['limit_pair','lock_x_pair']:
        ds=[]
        for rec in a:
            if rec[:2]!=['v2_phase',case]:continue
            f,b=map(int,rec[2:4])
            x=v=0.
            if case=='limit_pair':
                x=min(8,f)*b/128+max(0,f-8)/384
                v=b if f<=8 else 1/3
            ds.append((abs(float(rec[4])-x),abs(float(rec[7])-v)))
        assert len(ds)==64
        mx=max(q[0] for q in ds)
        mv=max(q[1] for q in ds)
        if mode=='host64':assert max(mx,mv)<1e-12
        analytic.append([mode,case,mx,mv])
table('analytic.csv',analytic)
summary=dict(profiles=stats,exact_phase_fields=2688,exact_rhs_values=896,exact_operations=2240,
    measured_fields_per_operation=len(ops['different']),paired_rows=1440,reference_axis_rows=matched,free_errors=errors,
    sdk_equal_edits_only=['include/d6x/host.hpp','include/d6z/host.h','lib/libD6BuildHost_double.a'],
    status='D6Z_RHS32_EXACT_ON_FROZEN_INPUTS',pure_double_original_match=False)
save('summary.json',(json.dumps(summary,indent=2)+'\n').encode())
print('PASS 448+448 RHS / 2688 phase fields / 2240 x',len(ops['different']),'operations / 1440 pair comparisons / 184 clients tests / 40+40 / 917+605')
