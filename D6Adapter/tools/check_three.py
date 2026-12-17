#!/usr/bin/env python3
"""Reconstruct exchanges and position increments from the SI boundary samples."""
import collections
import json
import math
from pathlib import Path
import re
import subprocess
import sys

if not __debug__: raise SystemExit('Run without -O')
root=Path(__file__).resolve().parents[1]
tag=sys.argv[1]
assert re.fullmatch('step13-[A-Za-z0-9_-]+',tag)
w,r=root/'build'/tag,root/'results'/tag
assert w==w.resolve() and r==r.resolve()
dest=r/'three'
dest.mkdir()
provider=w/'install/prep/lib/libD6Prep.so.1.0.0'
cases='loaded noB noC free swap negative servo servoLoad longSI longTGS batch single'.split()
key_header='config trial step'.split()
def fields(*names):
    return [name+'_'+k for name in names for k in 'ABC']
step_header=key_header+['d6Tgs','siRows','tgsRows','overlap']+fields(
    'loadF','loadT','feedbackF','feedbackT','beforeV','beforeW','afterV','afterW','beforeX','beforeAngle','afterX','afterAngle')
round_header=key_header+['round','d6SI','nativeSI']+fields('beforeV','beforeW','afterV','afterW')

def run(m,exe):
    out=subprocess.run([w/m/exe,provider,'all','--trace'],cwd=dest,capture_output=True,text=True)
    assert not out.returncode and not out.stderr,(exe,out.stderr[-600:])
    return out.stdout.splitlines()

def key(row):
    return int(row[0]),row[1],int(row[2])

def verify(s,rounds,record):
    code,trial,n=key(s)
    twist=int(code>=16)
    tgs=(code&1)^(((n-1)//16)&1)
    native=6 if twist else 3
    drive=1+twist
    count={'longSI':12,'longTGS':9}.get(trial,10)
    assert tuple(map(int,s[3:7]))==(tgs,native+(1-tgs)*drive,6+tgs*drive,min(count,10))
    assert len(rounds)==count
    for i,row in enumerate(rounds):
        assert tuple(map(int,row[3:6]))==(i,(1-tgs)*drive,native) and key(row)==key(s)
    data=list(map(float,s[7:]))
    read=[list(map(float,row[6:])) for row in rounds]
    assert all(math.isfinite(v) for row in [data]+read for v in row)
    def check(k,x,limit=1e-5):
        assert abs(x)<limit,(code,trial,n,k,x)
        record[k]=max(record.get(k,0),abs(x))
    for j in (0,3):
        def three(i):return data[i+j:i+j+3]
        load,force,initial,final,p0,p1=map(three,range(0,36,6))
        sign=-1 if trial=='negative' or n>32 else 1
        if trial not in ('servo','servoLoad'):
            check('driveError',force[0]-sign*(4*twist if j else 16),.001)
        if trial=='loaded' and (j==0 or twist):
            assert force[1]>.1 and force[2]>.1
        si=[0.]*3
        tg=[0.]*3
        advance=[0.]*3
        for i,row in enumerate(read):
            for k in range(3):
                before,after=row[k+j],row[k+j+6]
                following=read[i+1][k+j] if i+1<count else final[k]
                if i==0:check('externalLoadError',before-initial[k]-load[k]/128)
                si[k]+=after-before
                tg[k]+=following-after
                if k==2:check('privateFollowerLeak',after-before)
                if k==1:check('privateFollowerLeak',following-after)
                if i<8:advance[k]+=following/1024
                if i>=10:check('tailLeak',following-after)
        for k in range(3):
            check('poseError',p1[k]-p0[k]-advance[k],3e-6)
            check('momentumError',final[k]-initial[k]-(load[k]+(force[k] if k else force[0]-sum(force[1:])))/128)
        check('siExchangeError',si[1]-force[1]/128)
        check('tgsExchangeError',tg[2]-force[2]/128)
        check('siExchangeError',si[0]-((1-tgs)*force[0]-force[1])/128)
        check('tgsExchangeError',tg[0]-(tgs*force[0]-force[2])/128)
        check('angleGap' if j else 'positionGap',max(p1)-min(p1),.006)

def save(path,header,rows):
    with path.open('w') as stream:
        for row in [header]+rows:
            assert len(row)==len(header)
            print(*row,sep='\t',file=stream)

def validate(m):
    observed=run(m,'three_observed')
    stock=run(m,'three_replay')
    assert [l for l in observed if not l.startswith('sweep ')]==stock
    proof=[l for l in stock if l.startswith('three_pass ')]
    assert len(proof)==32 and {int(l.split()[1]) for l in proof}==set(range(32))
    samples=[l.split()[1:] for l in stock if l.startswith('sample ')]
    sweeps=[l.split()[1:] for l in observed if l.startswith('sweep ')]
    assert len(samples)==4416 and len(sweeps)==44192
    assert len(samples)+len(proof)+len(sweeps)==len(observed)
    groups=collections.defaultdict(list)
    for row in sweeps:groups[key(row)].append(row)
    expected={(c,t,n) for c in range(32) for t in cases for n in range(1,65 if t in ('batch','single') else 2)}
    assert set(groups)==set(map(key,samples))==expected
    peaks={}
    for s in samples:verify(s,groups[key(s)],peaks)
    lookup={key(s):s for s in samples}
    for code in range(32):
        for n in range(1,65):
            a,b=lookup[code,'batch',n],lookup[code,'single',n]
            assert a[3:]==b[3:]
            assert [x[3:] for x in groups[key(a)]]==[x[3:] for x in groups[key(b)]]
        pos,minusB,minusC,swap,servo,resisted=(lookup[code,t,1] for t in ('loaded','noB','noC','swap','servo','servoLoad'))
        assert float(minusB[14])<float(pos[14])<float(swap[14])
        assert float(minusC[15])<float(swap[15])<float(pos[15])
        assert float(resisted[13])>float(servo[13])
    # Corrupt copies in memory. A mistaken route, stale exchange or
    # duplicated integration must each fail independently.
    for mistake in ('owner','exchange','pose'):
        s=lookup[16,'loaded',1][:]
        rows=[x[:] for x in groups[key(s)]]
        if mistake=='owner':rows[0][4]='0'
        if mistake=='exchange':rows[1][7]=str(float(rows[1][7])+.01)
        if mistake=='pose':s[37]=str(float(s[37])*2)
        try:verify(s,rows,{})
        except AssertionError:continue
        raise AssertionError('undetected '+mistake)
    save(dest/(m+'-steps.tsv'),step_header,samples)
    save(dest/(m+'-rounds.tsv'),round_header,sweeps)
    (dest/(m+'-proof.log')).write_text('\n'.join(proof)+'\n')
    (dest/(m+'-stock.log')).write_text('\n'.join(stock)+'\n')
    report={}
    for mode in (0,1):
        rows=[s for s in samples if int(s[3])==mode]
        counts=[sum(int(s[i]) for s in rows) for i in (4,5,6)]
        assert len(rows)==2208 and counts[2]==22064
        report['AB'[mode]]=dict(steps=len(rows),siRows=counts[0],tgsRows=counts[1],overlap=counts[2])
    print(f'{m}: PASS 32 configs, 4416 observed and 4416 stock steps, 44192 SI sweeps, 44128 overlaps, 192 switches')
    return dict(routes=report,observed=len(samples),stock=len(samples),siSweeps=len(sweeps),
                switches=32*6,comparedSubsteps=32*64,peaks=peaks,rejected=['owner','exchange','pose'])

summary={m:validate(m) for m in ('float','double')}
(dest/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
