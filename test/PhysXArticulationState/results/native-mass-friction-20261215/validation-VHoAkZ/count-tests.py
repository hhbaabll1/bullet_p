from pathlib import Path
import csv, hashlib, json, math, re
import xml.etree.ElementTree as ET
D=Path(__file__).resolve().parent
tests={}
def table(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))
with (D/'new-tests.tsv').open('w',newline='') as handle:
    report=csv.writer(handle,delimiter='\t')
    report.writerow(['build','test','max_scaled','samples'])
    for m in ('double','float','sanitize','disabled'):
        t=D/m
        cases=[case for xml in t.rglob('*.xml') for case in ET.parse(xml).iter("testcase")]
        assert cases and all(c.find('failure') is None and c.find('error') is None and c.find('skipped') is None for c in cases)
        assert len(cases)==len({c.get('name') for c in cases})
        stamps=[s for s in t.rglob('*.exit')]
        assert stamps and all(int(s.read_text())==0 for s in stamps)
        assert not any(re.search('ERROR: AddressSanitizer|: runtime error:|LeakSanitizer: detected',s.read_text(errors="replace")) for s in t.rglob('*.log'))
        new=[c for c in cases if re.match('PhysXArticulationCache(Native)?_(mass_|precision_)',c.get('name'))]
        native=[c for c in new if 'Native_' in c.get('name')]
        peak=0; samples=0; state_peak=0
        for c in new:
            v=c.findtext('system-out','')
            metrics=dict(re.findall(r'(\w+)=([-0-9.e+]+)', v))
            if 'Native_' in c.get('name'):
                peak=max(peak,float(metrics['max_scaled']))
                samples+=int(metrics['samples'])
                state_peak=max(state_peak,*[float(metrics[k]) for k in ('max_linear_velocity','max_angular_velocity','max_joint_coordinate','max_pose_basis','max_pose_position')])
            report.writerow([m,c.get('name'),metrics.get('max_scaled',''),metrics.get('samples','')])
        assert (len(new),len(native))==((12,0) if m=='disabled' else (45,32))
        tests[m]=dict(passed=len(cases),new=len(new),sdk=len(native),samples=samples,max_scaled=peak,max_state=state_peak)
        print(m,tests[m])
        if m not in ('double','float'): continue
        trace=t/'traces'
        j=json.loads((trace/'summary.json').read_text())
        assert j['frames_per_route']==3200 and j['scenes']==33 and not j['uniform_total_misses']
        prev=D.parent/'baseline'/m
        old=json.loads((prev/'summary.json').read_text())
        assert j['trace_sha256'].keys()==old['trace_sha256'].keys()
        changed=[]
        for name,sha in j['trace_sha256'].items():
            filename=name+'.csv'
            assert hashlib.sha256((trace/filename).read_bytes()).hexdigest()==sha
            a=table(prev/filename); b=table(trace/filename)
            assert len(a)==len(b)
            assert [v for v in a if v['route']=='sdk']==[v for v in b if v['route']=='sdk'], name
            for x,y in zip(a,b):
                assert all(x[key]==y[key] for key in ('frame','time','load','dt','position_iters','velocity_iters','route')),name
            if a!=b:changed.append(name)
        f=table(trace/'friction.csv')
        totals={key:math.fsum(float(v['wall_n']) for v in f if v['route']==key) for key in ('full','mixed','sdk')}
        totals['scaled']=abs(totals['full']-totals['sdk'])/(1+totals['sdk'])
        tests[m]['friction']=totals
        tests[m]['changed_scenes']=changed
        print('friction',totals,'changed project traces',len(changed))
        print('max full_sdk',j['worst']['full_sdk'].get('total'))
(D/'test-summary.json').write_text(json.dumps(tests,indent=2)+'\n')

