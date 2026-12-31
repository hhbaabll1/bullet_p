"""Read live row evidence. Report exact checks separately from partial probes."""
import csv, collections, json, math
from pathlib import Path
def read(name):
    with open(name+'.csv',newline='') as f:return list(csv.DictReader(f))
assert __debug__
cases=read('cases')
domain=read('domain')
zero=read('zero_width')
assert len(domain)==381 and sum(i['accept']=='1' for i in domain)==128
assert all(int(i['revision_after'])==int(i['revision_before'])+int(i['accept']) for i in domain)
assert len(zero)==9 and all(int(i['old_rc'])>0 and i['hard']=='2' and i['soft']=='0' for i in zero)
assert len({(x['axis'],float(x['center'])) for x in zero})==9
assert 'invalid_com_rotation REJECT' in Path('run.log').read_text()
assert 'D6O COMPLETE samples='+str(len(cases)) in Path('run.log').read_text()
assert len(cases)==len(set(c['id'] for c in cases))
assert all(None not in x.values() and None not in x for x in cases)
def group(g):return [x for x in cases if x['group']==g]
def pref(*p):return [x for x in cases if x['name'].startswith(p)]
def near(*p):return [x for x in cases if any(z in x['name'] for z in p)]
def number(c,k):return int(c[k])
def done(c):return c['step']=='0'
def agree(c):return done(c) and c['live']=='1'
def match(c):return agree(c) and int(c['position_phases'])>0 and int(c['velocity_phases'])>0
def mask(code):
    d=[];i=code
    for _ in range(6):d.append(i%3);i//=3
    return tuple(d)
assert len(group('axes'))==4374
assert {x['name'] for x in group('axes')}=={'axes_%d_mode_%d_%s'%(i,m,d) for i in range(729) for m in range(3) for d in ('ab','ba')}
assert len(group('plans'))==36 and len(group('units'))==384 and len(group('invalid'))==16
assert all(number(x,'set')>0 and number(x,'preview')>0 for x in group('invalid'))
assert all(x['raw']=='0' for x in cases if x['preview']=='0')
assert sum(int(x['source_count'])==20 for x in cases)>=2
rowcount=collections.Counter();ident={};rowKinds=collections.Counter()
byid={x['id']:x for x in cases}
with open('rows.csv',newline='') as f:
    for x in csv.DictReader(f):
        c=byid[x['id']]
        assert done(c) and number(x,'row')==rowcount[x['id']]
        assert 0<=number(x,'origin')<number(c,'source_count')
        assert all(math.isfinite(float(x[k])) for k in ['position_rhs','velocity_rhs','inverse_diagonal','cfm','response','initial_speed','position_impulse','velocity_impulse'])
        rowcount[x['id']]+=1;rowKinds[x['kind']]+=1
        if c['group'] in ('units','bounce','small','omit','plans','width','anchor','signed'):
            ident.setdefault(x['id'],[]).append(x)
assert all(rowcount[c['id']]==number(c,'count') for c in cases)
assert sum(agree(c) for c in cases)>0
with open('differences.csv','w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=cases[0].keys());w.writeheader()
    for x in cases:
        if x['group']=='invalid':continue
        if (not match(x) or x['plan']=='0' or x['coeff']=='0' or float(x['max_transpose_diff'])!=0 or float(x['max_response_diff'])!=0):w.writerow(x)
# Hold one variable constant per pairing. Do not use a force signature as a motion signature.
values={}
for c in group('units'):
    mass,a,acc,forces,out,sign,scale,h=c['name'].split('_')
    values[(mass,a,acc,forces,out,sign,scale,h)]=c
assert len(values)==384
units=collections.Counter()
with open('equivalence.csv','w',newline='') as f:
    w=csv.writer(f);w.writerow('change left right completed motion_equal feedback_equal expected_bound_actual bound_match'.split())
    for labels,c in values.items():
        for pos,tag in ((2,'acceleration'),(3,'units'),(4,'output')):
            if labels[pos]!='0':continue
            other=list(labels);other[pos]='1';d=values[tuple(other)]
            good=match(c) and match(d)
            motion=good and all(c[k]==d[k] for k in ('vx','wx'))
            force=good and all(c[k]==d[k] for k in ('fx','tx'))
            expected=2*float(c['dt'])
            bound=good and all(len(ident.get(t['id'],[]))==1 and abs(float(ident[t['id']][0]['upper'])-expected)<1e-8 and abs(float(ident[t['id']][0]['lower'])+expected)<1e-8 for t in (c,d))
            w.writerow([tag,c['id'],d['id'],int(good),int(motion),int(force),expected,int(bound)])
            units[tag+'_matched']+=int(good);units[tag+'_motion_equal']+=int(motion);units[tag+'_feedback_equal']+=int(force);units[tag+'_bounds']+=int(bound)
mapping={}
def put(code,v,note):
    assert v and code not in mapping,code
    mapping[code]=dict(id=code,tests=len(v),preview=sum(x['raw']=='0' for x in v),steps=sum(done(x) for x in v),
            live=sum(agree(x) for x in v),two_phase=sum(match(x) for x in v),
            source_rows=sum(int(x['source_count']) for x in v),prepared_rows=sum(int(x['count']) for x in v),
            plan_exact=sum(x['plan']=='1' for x in v),coeff_exact=sum(x['coeff']=='1' for x in v),
            transpose_exact=sum(agree(x) and x['snapshot']=='1' and float(x['max_transpose_diff'])==0 for x in v),
            groups='|'.join(sorted(set(x['group'] for x in v))),scope=note)
axes=group('axes');edge=group('edges');plans=group('plans');drive=pref('drive_')
allx=[x for x in cases if x['group']!='invalid']
def select(fun):return [x for x in axes if fun(mask(int(x['name'].split('_')[1])))]
put('C01',axes+pref('free_zero_rows'),'729 masks x 3 modes x 2 orders; defaults and invalid overlap separately')
put('C02',group('invalid'),'domain.csv further tests 381 setters, 253 invalid and 128 accepted; raw SDK separate')
put('C03',axes+group('anchor'),'COM poses, nonzero local offsets and rotations; no scene-wide translation claim')
put('C04',group('anchor')+axes,'world, static, kinematic and dynamic anchors; two dynamic endpoints in reversed input order')
put('C05',group('signed')+pref('extended_'),'signed poses around pi and direct seeds; no arbitrary winding recovery')
put('C06',select(lambda q:2 in q[:3]),'mixed axis masks and swapped endpoints')
put('C07',select(lambda q:2 in q[3:])+pref('single_'),'angular masks and single swing degeneracy')
put('C08',pref('interval_')+group('width'),'inside, outside, equality, zero width and drives')
put('C09',pref('radial_'),'distance only and intervals together')
put('C10',pref('radial_direction','radial_zero'),'threshold and scale sweep')
put('C11',near('_twist_'),'twist short/extended and soft; zero width rejection separate')
put('C12',pref('swing_'),'one or both swing axes')
put('C13',near('_pyramid','_both'),'pyramid and combination; includes explicit invalid inputs')
put('C14',group('bounce'),'linear signed rebound around threshold, see rows.csv')
put('C15',pref('interval_','radial_soft')+near('_twist_soft_'),'stiffness, damping and combined limits')
put('C16',pref('swing_'),'activation below/equal/above')
put('C17',group('units')+pref('interval_'),'velocity sign, limits and drive tests')
for code,note in [('C18','three angular modes'),('C19','shared and separate swings'),('C20','twist and lock masks'),('C21','SLERP under locks'),('C22','antipodal target and velocity')]:
    put(code,drive,note)
for code,note in [('C23','force/acceleration, two inverse mass scales and three masses'),('C24','signed force and impulse units at two timesteps'),('C25','on/off linear and angular force output')]:
    put(code,group('units'),note+'; see equivalence.csv')
put('C26',plans+group('small'),'non-unit mass and inertia, zero and tiny scales; negative rejected separately')
put('C27',pref('single_')+near('_halfturn_','_oblique_'),'singular poses and adjacent poses; not a continuous SDK trajectory')
put('P01',allx,'all 22 raw fields after setter normalization, capacity minus one rejection on each nonempty batch')
put('P02',axes+plans,'both moving endpoints, eccentric offsets and identity-preserving live rows')
put('P03',axes,'sequential reconfiguration, preview side effects and live rows; no internal call counter')
put('P04',pref('free_zero_rows','radial_zero','interval_'),'legal empty batches separated from failure')
put('P05',group('omit')+pref('policies_'),'zero response distinguished from zero derivative; not a proof of actual compaction')
for j in range(4):put('P%02d'%(7+j),[x for x in plans if int(x['prep'])==j],'explicit controlled transform compared with actual prepared rows')
put('P11',plans+group('omit'),'actual mappings and T-transpose impulse reconstruction with snapshot')
put('P12',plans+group('small')+group('anchor'),'unit inertia independent transform oracle and actual response')
put('P13',group('small'),'small scaled-response flags, exact rejection versus successful step')
put('P14',group('small'),'tiny stiffness and damping toggles; coefficients measured on completed steps')
put('P15',plans+group('units')+group('bounce'),'coefficient oracle from observed initial speed and response; live limits in rows.csv')
put('A02',group('width'),'zero_width.csv compares old rejection, hard pair, soft centre zero, same axis and centre')
with open('coverage.csv','w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(mapping['C01']));w.writeheader();w.writerows(mapping.values())
summary=dict(samples=len(cases),setters=len(domain),expected_invalid=len(group('invalid'))+1,completed=sum(done(x) for x in cases),live_exact=sum(agree(x) for x in cases),phase_rows=sum(rowcount.values()),phase_both=sum(match(x) for x in cases),raw_rows=sum(number(x,'source_count') for x in cases),raw_nonempty=sum(number(x,'source_count')>0 for x in cases),max_rows=max(number(x,'source_count') for x in cases),prepared_kinds=rowKinds,unit_pairs=units,coverage_entries=len(mapping),zero_width=len(zero),zero_width_live=sum(z['hard_live']==z['soft_live']=='1' for z in zero),states={g:dict(collections.Counter('/'.join(x[k] for k in ('preview','step','live','plan','coeff')) for x in group(g))) for g in sorted(set(x['group'] for x in cases))})
Path('summary.json').write_text(json.dumps(summary,indent=2,sort_keys=True)+'\n')
print({k:v for k,v in summary.items() if k not in ('states','prepared_kinds')})
print(summary['states'])
