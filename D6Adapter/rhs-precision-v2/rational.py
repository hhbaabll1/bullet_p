#!/usr/bin/env python3
"""Replay both discrepant one-axis problems from rest positions using exact fractions.
Only the comparison pass reads measurements. No D6 code, inputs from traces or SDK.
The model is specific to two unforced unit-axis hard rows and the frozen 4+1 budget.
"""
from fractions import Fraction as F
from pathlib import Path
from collections import Counter
import argparse,csv,sys,io
if not __debug__:raise SystemExit("run without -O")
def rounded(width,x):
    if not x:return F()
    n,e0,e1={32:(24,-126,127),64:(53,-1022,1023)}[width]
    y=abs(x)
    e=y.numerator.bit_length()-y.denominator.bit_length()
    e-=int(y<F(2)**e)
    assert e<=e1
    unit=F(2)**(max(e,e0)+1-n)
    return round(x/unit)*unit

def single(x):return rounded(32,x)
def double(x):return rounded(64,x)
cases=['lock_x_pair','limit_pair']
profiles={'source':(single,single,single),'rhs32':(single,single,single),
          'host64':(double,double,double),'native':(double,double,double),
          'mixed64':(single,double,double),'source32':(single,single,single)}
limit_max=F((2**24-1)*2**104)
dt=F(1,128)
def run(mode,case):
    prep,row,integrate=profiles[mode]
    limit=case=='limit_pair'
    x=[F(),F()]
    v=[F(0),F(1)] if limit else [F(-1),F(2)]
    inv=prep(F(2,3))
    low=F(0) if limit else -limit_max
    axes=(1,-1) if limit else (1,)
    steps,phases,states={},{},{}
    for frame in range(1,33):
        # The source D6 constructs geometry in float even with double preparation.
        distance=single(single(x[1])-single(x[0]))
        speed=prep(row(v[1]-v[0]))
        terms=[]
        for sign in axes:
            gap=single(F(1,16)-sign*distance) if limit else -distance
            initial=prep(sign*speed*inv)
            bias=prep(-gap*inv/dt)
            biased=prep(bias+initial)
            velocity=biased if limit and gap>0 else initial
            terms.append((biased,velocity))
        totals=[F() for _ in axes]
        dv=[F(),F()]
        for sweep in range(1,6):
            for k,sign in enumerate(axes):
                rhs=terms[k][int(sweep==5)]
                da,db=sign*dv[0],-sign*dv[1]
                mulA,mulB=row(da*inv),row(db*inv)
                sub=row(rhs-mulA)
                raw=row(sub-mulB)
                previous=totals[k]
                cand=row(previous+raw)
                total=max(low,min(cand,limit_max))
                change=row(total-previous)
                applied=change if cand!=total else raw
                before=tuple(dv)
                dv[0]=row(dv[0]+row(sign*applied/2))
                dv[1]=row(dv[1]-sign*applied)
                totals[k]=total
                steps[(frame,sweep,k)]=dict(ja=sign,jb=-sign,aa=0,ab=0,invA=F(1,2),invB=1,
                    invDiag=inv,rhs=rhs,cfm=0,lower=low,upper=limit_max,dva=before[0],dvb=before[1],
                    dwa=0,dwb=0,previous=previous,begin=rhs,dotA=da,dotB=db,mulA=mulA,subA=sub,
                    mulB=mulB,raw=raw,candidate=cand,stored=total,applied=applied,storedDelta=change,
                    newA=dv[0],newB=dv[1],newWA=0,newWB=0)
            if sweep==4:
                pos=totals.copy()
                for b in range(2):
                    move=integrate(v[b]+dv[b])
                    x[b]=integrate(x[b]+integrate(dt*move))
        for b in range(2):
            v[b]=row(v[b]+dv[b])
            states[(frame,b)]=(x[b],v[b])
        for k in range(len(axes)):
            phases[(frame,k)]=(*terms[k],pos[k],totals[k],low,limit_max)
    return states,phases,steps

def compare(root):
    model={(mode,case):run(mode,case) for mode in profiles for case in cases}
    table=[['profile','scene','rhs','rhs_mismatch','impulse_bound','impulse_bound_mismatch',
            'state','state_mismatch','operations_fields','operations_mismatch']]
    errors=[]
    for mode in profiles:
        ref=mode=='source'
        d=root/'accepted/suite'/('rhs32' if ref else mode)
        stem='source' if ref else 'double'
        def read(name):
            with (d/name).open(encoding='utf8',newline='') as f:return list(csv.reader(f))
        states=read(stem+'.csv')
        phases=read(stem+'.phase.csv')
        ops=None if mode=='native' else (root/'reference.ops.csv' if ref else d/'ops.csv')
        if ops:
            with ops.open(encoding='utf8',newline='') as f:trace=list(csv.DictReader(f))
        for c in cases:
            a,b,t=model[mode,c]
            n=Counter()
            def check(kind,key,x,y):
                if float(x)!=float(y):
                    if n[kind+'err']==0:errors.append((mode,c,kind,key,float(x),float(y)))
                    n[kind+'err']+=1
                n[kind]+=1
            for line in states:
                if line[0]!=('source' if ref else 'v2_phase') or line[1]!=c:continue
                key=(int(line[2]),int(line[3]))
                for j,val in enumerate(a.pop(key)):check('state',(key,j),val,line[4+3*j])
            for line in phases:
                if line[0]!=c:continue
                key=(int(line[1]),int(line[2]))
                for j,val in enumerate(b.pop(key)):check('rhs' if j<2 else 'bound',(key,j),val,line[3+j])
            if ops:
                for line in trace:
                    if line['case']!=c:continue
                    key=tuple(int(line[q]) for q in ('frame','sweep','row'))
                    for j,val in t.pop(key).items():check('ops',(key,j),val,line[j])
            assert not a and not b and (not ops or not t)
            table.append([mode,c,*[n[k+s] for k in ('rhs','bound','state','ops') for s in ('','err')]])
    for err in errors:print('first difference predicted vs measured:',err)
    if errors:raise SystemExit('rational model mismatch')
    assert sum(t[2] for t in table[1:])==1152
    assert sum(t[4] for t in table[1:])==2304
    assert sum(t[6] for t in table[1:])==1536
    assert sum(t[8] for t in table[1:])==74400
    stream=io.StringIO(newline='')
    csv.writer(stream,lineterminator='\n').writerows(table)
    return stream.getvalue().encode('utf8')
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('results',type=Path)
    p.add_argument('--write',type=Path)
    p.add_argument('--verify',type=Path)
    args=p.parse_args()
    data=compare(args.results)
    if args.write:
        with args.write.open('xb') as f:f.write(data)
    if args.verify:assert args.verify.read_bytes()==data
    print('RATIONAL PASS 1152 RHS / 2304 impulse and bound / 1536 state / 74400 operation fields')
