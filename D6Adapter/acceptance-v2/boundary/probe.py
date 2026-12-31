"""Use the same compiled libraries and ABI as the latest tree-v2 route suite."""
import csv,json,math,shlex,subprocess,sys
from pathlib import Path
if not __debug__:raise RuntimeError("run without -O")
R=Path(sys.argv[1]).resolve()/'boundary'
T=Path(sys.argv[2]).resolve()
W=T.parent/'boundary'
R.mkdir()
W.mkdir()
source=Path(__file__).resolve().with_name('loaded.cpp')
commands=json.loads((T/'compile_commands.json').read_bytes())
def run(cmd):
    with (R/'build.log').open('a') as f:
        print(shlex.join(cmd),file=f,flush=True)
        subprocess.run(cmd,cwd=T,stdout=f,stderr=subprocess.STDOUT,check=True)
table=[['host','id','route','native','option','reference','status','velocity_delta','spin_delta','tangent_delta','observation']]
for p in ['float','double']:
    label='contact_routing_'+p
    entry,=[e for e in commands if label+'.dir/' in e['command'] and e['file'].endswith('/routing.cpp')]
    cmd=shlex.split(entry['command'])
    orig=cmd[cmd.index('-o')+1]
    obj=str(W/(p+'.o'))
    cmd[cmd.index('-o')+1]=obj
    cmd[cmd.index(entry['file'])]=str(source)
    cmd.extend(['-I',str(Path(entry['file']).parent)])
    run(cmd)
    cmd=shlex.split((T/'CMakeFiles'/(label+'.dir')/'link.txt').read_text())
    cmd[cmd.index(orig)]=obj
    exe=str(W/p)
    cmd[cmd.index('-o')+1]=exe
    run(cmd)
    out=R/(p+'.csv')
    run([exe,str(T/'mapping/base/libD6Build.so.2.0.0'),str(out)])
    data=list(csv.DictReader(out.open()))
    m={(r['id'],r['route'],r['native'],r['option']):r for r in data}
    assert len(m)==len(data)==48
    for (i,route,n,opt),r in m.items():
        if opt=='0':continue
        ref='1' if i=='F07' and opt!='1' else '0'
        s=m[i,route,n,ref]
        assert m[i,route,n,'0']['status']=='0'
        def diff(keys):
            return max(abs(float(s[k])-float(r[k])) for k in keys.split())
        a,b,c=diff('vx vy vz'),diff('wx wy wz'),diff('tangent')
        assert all(map(math.isfinite,(a,b,c)))
        result='rejected' if r['status']!='0' else 'reference_rejected' if s['status']!='0' else 'changed' if max(a,b)>0 else 'identical'
        if i=='F06' and opt=='3':assert result=='changed' and c>1e-4
        table.append([p,i,route,n,opt,ref,r['status'],a,b,c,result])
with (R/'summary.csv').open('w',newline='') as f:csv.writer(f).writerows(table)
for i in ('F06','F07','F08'):
    for opt in ('1','2','3'):
        matches=[r for r in table if r[1]==i and r[4]==opt]
        print(i,opt,len(matches),sorted({r[-1] for r in matches}),max(max(r[7:9]) for r in matches))
