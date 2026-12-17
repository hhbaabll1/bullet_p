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
    report.writerow(['build','test','actor_preview_error','sdk_sequence'])
    for m in ('double','float','sanitize','disabled'):
        t=D/m
        cases=[case for xml in t.rglob('*.xml') for case in ET.parse(xml).iter("testcase")]
        assert cases and all(c.find('failure') is None and c.find('error') is None and c.find('skipped') is None for c in cases)
        assert len(cases)==len({c.get('name') for c in cases})
        stamps=[s for s in t.rglob('*.exit')]
        assert stamps and all(int(s.read_text())==0 for s in stamps)
        assert not any(re.search('ERROR: AddressSanitizer|: runtime error:|LeakSanitizer: detected',s.read_text(errors="replace")) for s in t.rglob('*.log'))
        new=[c for c in cases if re.match('^PhysX(Runtime(Native)?_events_|Reports(Native)?_((rigid|tree)_)?capacity_)',c.get('name'))]
        native=[c for c in new if 'Native_' in c.get('name')]
        actors=[c for c in new if '_events_' in c.get('name')]
        capacity=[c for c in new if '_capacity_' in c.get('name')]
        peak=0
        traces={}
        for c in new:
            name=c.get('name')
            v=c.findtext('system-out','')
            if name.startswith('PhysXRuntimeNative_events_'):
                match=re.search(r'sdk=([ASW|]+) local=([ASW|]+) max_error=([0-9.e+-]+)',v)
                assert match and match[1]==match[2] and match[1].count('|')==6, (name,v)
                value=float(match[3])
                assert math.isfinite(value) and value<2e-5
                peak=max(peak,value)
                traces[name]=match[1]
                report.writerow([m,name,value,match[1]])
            elif name.startswith('PhysXReportsNative_capacity_'):
                ref=re.search(r'capacity_\w+ sdk ([ABCTWS|]+) breaks=',v)
                local=re.search(r'project ([ABCTWS|]+) breaks=',v)
                assert ref and local and ref[1]==local[1],(name,v)
                traces[name]=ref[1]
                report.writerow([m,name,'',ref[1]])
            else:
                report.writerow([m,name,'',''])
        assert (len(new),len(native),len(actors),len(capacity))==((24,0,24,0) if m=='disabled' else (142,42,33,109)),(m,len(new),len(native),len(actors),len(capacity))
        tests[m]=dict(passed=len(cases),new=len(new),sdk=len(native),events=len(actors),capacity=len(capacity),actor_preview_max_error=peak if native else None)
        (t/'callback-sequences.json').write_text(json.dumps(traces,indent=2)+'\n')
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

