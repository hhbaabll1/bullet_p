"""Independent A11 reference. One driven axis, two hard axes and a free control."""
from pathlib import Path
import csv, math, struct, sys

root=Path(sys.argv[1])
def f(x):
    return struct.unpack("f",struct.pack("f",x))[0]
def read(name,kind):
    with (root / ("loads_"+kind+"_"+name+".csv")).open() as file:
        return [{k:float(v) for k,v in r.items()} for r in csv.DictReader(file)]
def require(test,*detail):
    if not test:
        raise RuntimeError(detail)
def diff(x,y):
    require(math.isfinite(x) and math.isfinite(y),x,y)
    return abs(x-y)
def row_check(k,x,y):
    global worst
    e=diff(x,y)
    require(e<=1.e-6,mode,idx,k,x,y,e)
    worst=max(worst,e)

arms=[(0,0,0),(0,.5,0),(0,0,-.25),(.5,-.25,1)]
pos=[1/256,-1/512,1/128]
p0=[.25,-.375,.125]
w0=[.5,.25,-.125]
modes=['scalar','simd','float','double']
refrows=read('scalar','rows')
refstates=read('scalar','state')
summary=[]
for mode in modes:
    rows=read(mode,'rows')
    states=read(mode,'state')
    require(len(rows)==576 and len(states)==384,mode,len(rows),len(states))
    worst=0.
    witnesses=0
    actual=[]
    for idx in range(192):
        group=rows[idx*3:idx*3+3]
        a=group[0]
        dt=a['dt']
        load=int(a['load'])
        x,y,z=arms[int(a['arm'])]
        # r x e_axis, unnegated. Body B appears with a minus in the solver.
        j=[(0,z,-y),(-z,0,x),(y,-x,0)]
        v=[u+(dt*t if load&1 else 0) for u,t in zip(p0,[4,-8,2])]
        w=[u+(dt*t if load&2 else 0) for u,t in zip(w0,[4,4,-4])]
        constrained_v=v[:]
        constrained_w=w[:]
        displacement=v[:]
        for n,r in enumerate(group):
            axis=int(r['axis'])
            require(r['id']==idx and r['k']==n and axis==[2,0,1][n],mode,idx,r)
            expected_speed=-v[axis]-sum(j[axis][u]*w[u] for u in range(3))
            response=.5+sum(j[axis][u]**2/(1<<u) for u in range(3))
            if n==0:
                m=dt*(16*dt+4)
                cfm=1/(1+m*response)
                inv=m*cfm
                rhs=vrhs=(dt*(-8+16*pos[axis])-m*expected_speed)*cfm
                limit=2*dt if a['force_limit'] else 2
                require(r['hi']==limit and r['lo']==-limit,mode,idx,'bounds',r,limit)
                witnesses+=int(a['force_limit'] and f(1/f(1/dt))!=dt)
            else:
                inv=1/response
                cfm=0
                vrhs=-expected_speed*inv
                rhs=vrhs+pos[axis]*inv/dt
            for k,t in zip(('speed','inv','cfm','rhs','vrhs'),(expected_speed,inv,cfm,rhs,vrhs)):
                row_check(k,r[k],t)
            displacement[axis]-=.5*r['pi']
            constrained_v[axis]-=.5*r['vi']
            for u in range(3):
                constrained_w[u]-=j[axis][u]*r['vi']/(1<<u)
        for b in range(2):
            measured=states[2*idx+b]
            require(measured['id']==idx and measured['body']==b,mode,idx,b)
            start=[2,0,0] if b else pos
            actual_v=v if b else constrained_v
            actual_w=w if b else constrained_w
            motion=v if b else displacement
            for u,k in enumerate('xyz'):
                row_check(k,measured[k],start[u]+dt*motion[u])
                row_check('v'+k,measured['v'+k],actual_v[u])
                row_check('w'+k,measured['w'+k],actual_w[u])
    require(witnesses==32,mode,witnesses)
    for name,source,reference,fields in [
        ('metadata',rows,refrows,'id dt arm load force_limit restart k axis lo hi'),
        ('speed',rows,refrows,'speed'),('coefficients',rows,refrows,'cfm inv'),
        ('rhs',rows,refrows,'rhs vrhs'),('impulses',rows,refrows,'pi vi'),
        ('state',states,refstates,'x y z vx vy vz wx wy wz')]:
        delta=[diff(x[k],y[k]) for x,y in zip(source,reference) for k in fields.split()]
        require(max(delta)<=(0 if name=='metadata' else 1.e-6),mode,name,max(delta))
        summary.append((mode,name,len(delta),sum(d!=0 for d in delta),max(delta),worst,witnesses))
with (root/'loads_summary.csv').open('x') as out:
    w=csv.writer(out)
    w.writerow('mode,group,checks,nonexact_vs_scalar,max_vs_scalar,max_independent,reciprocal_witnesses'.split(','))
    w.writerows(summary)
print('LOAD PASS 192 inputs x 4 paths, 2304 rows, 1536 body states')
print(*summary,sep='\n')
