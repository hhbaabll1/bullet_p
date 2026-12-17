from pathlib import Path
import csv
D=Path(__file__).resolve().parent.parent
CX=D/'double/complex'
def rows(f):
    with f.open() as h:
        return {(v['route'],int(v['frame'])): v for v in csv.DictReader(h)}
def columns(path,keys):
    return {k:tuple(v[n] for n in keys) for k,v in rows(path).items()}
def response(data, route):
    return tuple([i for (r,i),s in data.items() if r==route and int(s['ccd%d_hits'%probe])] for probe in range(2))
p=D/'diagnostics'
with (p/'before-after.tsv').open('w',newline='') as h:
    writer=csv.writer(h,delimiter='\t')
    writer.writerow(['case','route','observable','before','after','reference'])
    for case in ('cx_ccd_links','cx_ccd_stagger'):
        a=rows(p/'before-ccd'/(case+'.csv'))
        b=rows(CX/(case+'.csv'))
        for route in ('mixed','full'):
            x=response(a,route)
            y=response(b,route)
            z=response(b,'sdk')
            assert x==([1],[] if case=='cx_ccd_links' else [2]) and y==z==([1],[1])
            writer.writerow([case,route,'impact frames per probe',x,y,z])
    keys=['anchors','friction_rows']
    case='cx_restore'
    first=p/'before-patch-cache'
    name=case+'.csv'
    for route in ('mixed','full'):
        k=route,192
        x=columns(first/(name+'.resume'),keys)[k]
        y=columns(CX/(name+'.resume'),keys)[k]
        z=columns(CX/name,keys)[k]
        assert x==('1','2') and y==z==columns(first/name,keys)[k]==('2','4')
        writer.writerow([case,route,'anchors, friction_rows at 192 vs uninterrupted',x,y,z])
print((p/'before-after.tsv').read_text())

