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
    report.writerow(['build','test','max_error','steps'])
    for m in ('double','float','sanitize','disabled'):
        t=D/m
        cases=[case for xml in t.rglob('*.xml') for case in ET.parse(xml).iter("testcase")]
        assert cases and all(c.find('failure') is None and c.find('error') is None and c.find('skipped') is None for c in cases)
        assert len(cases)==len({c.get('name') for c in cases})
        stamps=[s for s in t.rglob('*.exit')]
        assert stamps and all(int(s.read_text())==0 for s in stamps)
        assert not any(re.search('ERROR: AddressSanitizer|: runtime error:|LeakSanitizer: detected',s.read_text(errors="replace")) for s in t.rglob('*.log'))
        new=[c for c in cases if re.match('PhysX(Runtime(Native)?_(forces_|loads_|disabled_)|Lifecycle_disabled_)',c.get('name'))]
        native=[c for c in new if 'Native_' in c.get('name')]
        peak=0; per_group={'loads':0.0,'disabled':0.0}
        steps=0
        for c in new:
            v=c.findtext('system-out','')
            name=c.get('name')
            if 'Native_' in name:
                value=float(re.search(r'\bmax_error=([-0-9.e+]+)',v)[1])
                assert math.isfinite(value)
                group='disabled' if 'disabled_' in name else 'loads'
                n=5 if group=='disabled' else 7
                peak=max(peak,value)
                per_group[group]=max(per_group[group],value)
                steps+=n
                report.writerow([m,name,value,n])
            else:
                report.writerow([m,name,'',''])
        assert (len(new),len(native))==((39,0) if m=='disabled' else (68,19)),(m,len(new),len(native))
        tests[m]=dict(passed=len(cases),new=len(new),sdk=len(native),native_steps=steps,max_error=peak,group_max_error=per_group)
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

