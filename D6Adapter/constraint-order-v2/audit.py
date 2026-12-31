from pathlib import Path
import os,sys,json,csv,subprocess as sp,hashlib
from check import check,rows,strict
assert __debug__
W,R,R4,R22,F=[Path(os.environ[k]) for k in 'W R R4 R22 F4'.split()]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(name,header,items):
    with (R/name).open('w',newline='') as f:
        w=csv.writer(f);w.writerow(header.split());w.writerows(items)
def registry(f):
    records=[line.split(',')[1:] for line in f.read_text().splitlines() if line.startswith('registry,')]
    mapped={(r[0],r[1]):r[2:] for r in records}
    assert len(mapped)==len(records)
    return mapped
summary={}
for name in ('four','raw','far','order4','order16'):
    d='four' if name=='four' else name+'-four'
    reg=registry(R/(d+'.log'))
    stats,vals=check(name,R/d/'frames.csv',R/d/'events.csv',reg,R/('off-'+name))
    assert len(reg)==stats['total_frames']
    summary[name]=stats
    save(name+'-order.csv','route reverse_id forward_id frame dx dv di dfdt',vals)
    save(name+'-registry.csv','id frame route reverse registered first_si first_tgs islands discrete mixed',[[*k,*v] for k,v in reg.items()])
    if name.startswith('order'):
        n=int(name[5:])
        controls=[v for v in rows(R22/'controls/orders.csv') if int(v['position'])==n]
        assert len(controls)==288
        off_first={v[1]:v[-1] for v in (l.split(',') for l in (R/('off-'+name+'.log')).read_text().splitlines()) if v[0]=='batch_first'}
        assert len(off_first)==48
        assert all(x['first']!=x['reverse_first'] for x in controls)
        assert all(off_first[i]!=off_first[j] and reg[i,t][3]==reg[j,t][3]==off_first[j] for _,i,j,t,*_ in vals)
    print(name,stats,flush=True)
assert summary['four']['off_outside'].get('1')==180 and summary['four']['off_outside'].get('3A')==2100
if '--early' in sys.argv:sys.exit(0)
summary['builds']={'four':'Release','four_tree':'ASan+UBSan','four_checked':'Debug + libstdc++ assertions','four_public2':'relocated SDK'}
for role in summary['builds']:
    for prefix in ('','far-','order4-','order16-'):
        for x in ('frames.csv','events.csv'):
            assert sha(R/(prefix+role)/x)==sha(R/(prefix+'four')/x),(role,prefix,x)
if not (R/'analysis').exists():
    with (R/'analysis.log').open('w') as o:sp.run(['python3','-B',F/'analyze11.py',R],stdout=o,stderr=sp.STDOUT,check=True)
x=list(rows(R/'analysis/registration_order.csv'))
assert len(x)==4968 and all(all(float(r[k])==0 for k in ('dx','dv','di','dfdt')) for r in x)
a=list(rows(R/'analysis/translation_cases.csv'))
assert len(a)==552 and not any(int(r['outside_frames']) for r in a)
for v in ('four','far'):
    records=list(rows(R/('four' if v=='four' else 'far-four')/'frames.csv'))
    assert len(records)==summary[v]['total_frames']
    ref={}
    for x in records:
        key=tuple(x[k] for k in 'route policy driver tgs_float capped reverse switching idle frame'.split())
        if x['offset']=='0':ref[key]=x
    pairs=0
    for x in records:
        if x['offset']=='0':continue
        key=tuple(x[k] for k in 'route policy driver tgs_float capped reverse switching idle frame'.split())
        y=ref[key]
        assert all(x[k]==y[k] for k in x if k not in ('id','offset','a','b','c'))
        assert max(abs(float(x[k])-float(y[k])) for k in ('a','b','c'))<=1e-5
        pairs+=1
    assert pairs==(6624 if v=='four' else 7464)
    summary[v]['translation_frames']=pairs
(R/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print('All four builds and 22.4 translation gates PASS')
