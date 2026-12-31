"""Repeat only the two linear pair cases, synchronizing input from FP32 before each step."""
from pathlib import Path
import csv, math, sys, subprocess as sp, shlex, json, collections
S=Path(__file__).resolve().parent
R,W=map(lambda n:Path(n).resolve(),sys.argv[1:])
D=R/'sync'
D.mkdir()
data=list(csv.reader((R/'source.csv').open()))
pairs=['lock_x_pair','limit_pair']
lines=[]
for scene in pairs:
    for index in [0,1]:
        a=[(int(f),x,v) for e,c,f,b,x,q,w,v,o in data if c==scene and int(b)==index]
        assert [r[0] for r in a]==list(range(1,33))
        for n,x,v in a:
            if n==32:break
            lines.append('if(std::strcmp(c.name,"%s")==0 && frame==%d)set(%s,%s,%s);'%(scene,n+1,'ab'[index],x,v))
s=(S/'live.cpp').read_text()
a='            OK(phases.step'
b='    for(auto r:{SI,Advanced,TGS,TwoPhase})for(const auto& c:finalcase::cases)run(c,r);'
assert s.count(a)==s.count(b)==1
s=s.replace(b,'    for(const auto& c:finalcase::cases) if(!std::strcmp(c.name,"lock_x_pair") || !std::strcmp(c.name,"limit_pair"))run(c,TwoPhase);')
s=s.replace(a,"""
            auto set=[](btRigidBody& body,double x,double v) {
                auto tr=btTransform::getIdentity();tr.setOrigin(btVector3(x,0,0));
                body.setCenterOfMassTransform(tr);body.setInterpolationWorldTransform(tr);
                body.setLinearVelocity(btVector3(v,0,0));body.setAngularVelocity(btVector3(0,0,0));
                body.setInterpolationLinearVelocity(btVector3(v,0,0));body.setInterpolationAngularVelocity(btVector3(0,0,0));
                CHECK(body.getCenterOfMassPosition().x()==x && body.getLinearVelocity().x()==v);
            };
""" + '\n'.join(lines)+'\n'+a)
(D/'sync.cpp').write_text(s)
cm=json.loads((W/'compile_commands.json').read_text())
def read(file):
    return {(c,int(f),int(k)):list(map(float,l)) for c,f,k,*l in csv.reader(file.open()) if c in pairs}
ref=read(R/'source.phase.csv')
raw=list(csv.DictReader((R/'phase-deltas.csv').open()))
assert len(ref)==96
summary={}
rows=[]
for p in ('float','double'):
    target='live_'+p
    c,=[x for x in cm if '/'+target+'.dir/' in x['command']]
    args=shlex.split(c['command'])
    obj=args[args.index('-o')+1]
    args[args.index('-o')+1]=str(W/('sync_'+p+'.o'))
    args[args.index(c['file'])]=str(D/'sync.cpp')
    link=shlex.split((W/('CMakeFiles/'+target+'.dir/link.txt')).read_text())
    link[link.index(obj)]=str(W/('sync_'+p+'.o'))
    exe=str(W/('sync_'+p))
    link[link.index('-o')+1]=exe
    for cmd in [args,link]:
        print(shlex.join(cmd),flush=True)
        sp.run(cmd,cwd=W,check=True)
    with (D/(p+'.csv')).open('w') as f:
        sp.run([exe,str(W.parent/'tree/install/lib/libD6Build.so.2'),str(D/(p+'.phase.csv'))],stdout=f,check=True)
    sync=read(D/(p+'.phase.csv'))
    assert sync.keys()==ref.keys()
    groups=collections.defaultdict(lambda:dict(continuous=0,paired=0,paired_max=0,first=None))
    for k,values in ref.items():
        for i,label in enumerate(('position_rhs','velocity_rhs','position_total','velocity_total','lower','upper')):
            item,=[x for x in raw if (x['case'],int(x['frame']),int(x['row']))==k and x['precision']==p and x['field']==label]
            assert float(item['source'])==values[i]
            tol=float(item['tolerance'])
            delta=abs(values[i]-sync[k][i])
            assert math.isfinite(delta)
            g=groups[k[0]+'/'+label]
            g['continuous']+=int(item['inside']=='0')
            g['paired']+=int(delta>tol)
            g['paired_max']=max(g['paired_max'],delta)
            if item['inside']=='0' and g['first']==None:g['first']=k[1:]
            rows.append([p,*k,label,values[i],item['v2'],sync[k][i],tol,item['inside'],int(delta<=tol)])
    summary[p]=groups
with (D/'comparison.csv').open('w',newline='') as f:
    out=csv.writer(f)
    out.writerow('precision scene frame row field original rollout synchronized tolerance rollout_pass sync_pass'.split())
    out.writerows(rows)
(D/'summary.json').write_text(json.dumps(summary,indent=1))
print('RHS matching inputs',[(k,v) for k,v in summary['double'].items() if v['continuous'] or v['paired']])
