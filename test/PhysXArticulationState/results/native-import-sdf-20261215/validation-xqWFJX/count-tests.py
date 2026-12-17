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
    report.writerow(['build','test','observations'])
    for m in ('double','float','sanitize','disabled'):
        t=D/m
        cases=[case for xml in t.rglob('*.xml') for case in ET.parse(xml).iter("testcase")]
        assert cases and all(c.find('failure') is None and c.find('error') is None and c.find('skipped') is None for c in cases)
        assert len(cases)==len({c.get('name') for c in cases})
        stamps=[s for s in t.rglob('*.exit')]
        assert stamps and all(int(s.read_text())==0 for s in stamps)
        assert not any(re.search('ERROR: AddressSanitizer|: runtime error:|LeakSanitizer: detected',s.read_text(errors="replace")) for s in t.rglob('*.log'))
        new=[c for c in cases if re.match('^PhysXGeometry(Native)?_import_',c.get('name'))]
        native=[c for c in new if 'Native_' in c.get('name')]
        assert (len(new),len(native))==((5,0) if m=='disabled' else (85,20)),(m,len(new),len(native))
        tests[m]=dict(passed=len(cases),new=len(new),sdk=len(native))
        peak=[0.,0.,0.]
        point_error=0.
        poses=points=rollouts=rejected=0
        shifts={}
        for c in sorted(new,key=lambda v:v.get('name')):
            name=c.get('name')
            v=c.findtext('system-out','').strip()
            report.writerow([m,name,' '.join(v.splitlines())])
            if c in native and '_scene' in name:
                match=re.search(r'frames=4 position=(\S+) linear=(\S+) angular=(\S+)',v)
                assert match,(name,v)
                rollouts+=1
                for k in range(3):
                    value=float(match[k+1])
                    assert math.isfinite(value) and value<2e-5
                    peak[k]=max(peak[k],value)
            elif c in native:
                match=re.search(r'cases=12 points=(\d+) empty=2 max_error=(\S+)',v)
                assert match and float(match[2])<2e-5,(name,v)
                point_error=max(point_error,float(match[2]))
                poses+=12
                points+=int(match[1])
            elif name.endswith('_invalid'):
                rejected+=int(re.search(r'rejected=(\d+)',v)[1])
            elif name.endswith('_data'):
                match=re.search(r'separation=(\S+) shifted=(\S+)',v)
                assert match and float(match[1])-float(match[2])>.015
                shifts[name]=[float(match[1]),float(match[2])]
        if native:
            assert rollouts==15 and poses==60 and points>0 and len(shifts)==5 and rejected==157, (rollouts,poses,points,shifts,rejected)
            tests[m].update(positions=poses,points=points,point_error=point_error,rollouts=rollouts,frames=rollouts*4,peak_position_linear_angular=peak,invalid_inputs=rejected,shifted_separation=shifts)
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
            assert hashlib.sha256((prev/filename).read_bytes()).hexdigest()==old['trace_sha256'][name]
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
        tests[m]['changed_sha256']=[name for name,sha in j['trace_sha256'].items() if sha!=old['trace_sha256'][name]]
        tests[m]['scenes']=j['scenes']
        tests[m]['frames_per_route']=j['frames_per_route']
        tests[m]['max_full_sdk']=j['worst']['full_sdk'].get('total')
        print('friction',totals,'changed project traces',len(changed))
        print('max full_sdk',j['worst']['full_sdk'].get('total'))
(D/'test-summary.json').write_text(json.dumps(tests,indent=2)+'\n')

