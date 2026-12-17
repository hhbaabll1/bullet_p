#!/usr/bin/env python3
"""Validate the complete TGS route trace and compare it to a stock replay."""
import itertools
import json
import math
import re
import subprocess
import sys
from pathlib import Path

if not __debug__:
    raise SystemExit('Run without -O')
A=Path(__file__).resolve().parents[1]
tag=sys.argv[1]
assert re.fullmatch('step13-[a-zA-Z0-9_-]+',tag)
W,R=A/'build'/tag,A/'results'/tag
assert W.resolve()==W and R.resolve()==R
so=W/'install/prep/lib/libD6Prep.so.1.0.0'
dest=R/'tgs'
dest.mkdir()
pair={'Distance':1,'Fixed':6,'Revolute':5,'Prismatic':5,'Spherical':3,'BuiltinD6':1}
steps=dict.fromkeys(pair,135)
steps.update(Gear=132,RackAndPinion=132,ContactFriction=131)
keys=list(itertools.product(steps,('connector','referenced'),('host','native')))
header=('case registration arithmetic step expected1D actual1D manifolds normals tangents '
        'bulletJointRows bulletContactRows interleaved sceneFallbackPairs solveGroups '
        'siJointInputs siManifoldInputs siJointConverterCalls siContactConverterCalls')
def run(exe,m,*args):
    p=subprocess.run([W/m/exe,so,*args],cwd=dest,capture_output=True,text=True)
    assert p.returncode==0,(m,exe,p.stderr[-900:])
    return p.stdout.splitlines()

def validate(lines,observed):
    trace=[]
    proof=[]
    counts={key:0 for key in keys}
    passes=set()
    for line in lines:
        fields=line.split()
        if fields[0]!='route':
            proof.append(line)
            if fields[0]=='tgs_pass':
                key=tuple(fields[1:4])
                assert fields[4]==f'steps={steps[key[0]]}' and key not in passes
                passes.add(key)
            continue
        assert len(fields)==19,line
        key=tuple(fields[1:4])
        name=fields[1]
        counts[key]+=1
        n,expected,actual,man,normal,friction,*other=map(int,fields[4:])
        assert n==counts[key] and n<=steps[name],line
        if name in pair:
            rows=1 if n==4 else pair[name]+1
        elif name=='ContactFriction':
            rows=2
        else:
            rows=11 if n==4 else 12
        assert expected==actual==rows,line
        active=name=='ContactFriction' and n<=130
        assert (man,normal,friction)==((1,1,2) if active else (0,0,0)),line
        assert other[:7]==[0]*7,line
        assert other[7:]==[int(observed)]*2,line
        trace.append(fields[1:])
    assert set(keys)==passes
    assert counts=={k:steps[k[0]] for k in keys}
    return trace,proof

def metrics(line):
    return {a:float(b) for word in line.split() if '=' in word and not word.startswith('trial=') for a,b in [word.split('=',1)]}

def check_proof(proof):
    peaks=[0.,0.,0.]
    for name,registration,arithmetic in keys:
        where=f'{name} {registration} {arithmetic} '
        if name in pair:
            lines=[l for l in proof if l.startswith('joint_proof '+where)]
            assert len(lines)==1
            v=metrics(lines[0])
            for k,t in [('drive',.125),('reaction',.0625),('loadedReaction',.078125),
                        ('velocity',.0625),('detached',.125)]:
                assert abs(v[k]-t)<4e-5,lines[0]
            assert v['resisted']>v['servo']>0
        elif name=='ContactFriction':
            prefix='contact_proof typed=%d nativeFloat=%d '%(registration=='referenced',arithmetic=='native')
            lines=[l for l in proof if l.startswith(prefix)]
            assert len(lines)==1
            v=metrics(lines[0])
            assert v['steps']==131 and v['pcm']==130
            for k,t in [('Jn',.125),('Jt',-.0625),('vx',2-(16/9+.0625)*(8/9)**7),
                        ('smoothDriveX',2*(1-(8/9)**8)),('reverseVx',-v['vx'])]:
                assert abs(v[k]-t)<3e-5,lines[0]
            assert abs(v['driveX']+v['Jt']-v['vx'])<3e-5
        else:
            a,b=(2,1) if name=='Gear' else (1,-2)
            for trial in ('positive','negative','load','detached','sustained'):
                lines=[l for l in proof if l.startswith('coupling_proof '+where+'trial='+trial+' ')]
                assert len(lines)==1
                v=metrics(lines[0])
                if trial=='sustained':
                    assert v['steps']==128 and v['phase']<.003 and v['afterKick']<.003 and v['residual']<.0002
                    peaks=[max(x,v[k]) for x,k in zip(peaks,('phase','afterKick','residual'))]
                else:
                    motor=(-1 if trial=='negative' else 1)/32
                    kick=math.copysign(1/128,b) if trial=='load' else 0
                    lam=0 if trial=='detached' else -(a*motor+b*kick)/5
                    for k,t in [('motorJ',motor),('driverJ',a*lam),('followerJ',b*lam),
                                ('omega',motor+a*lam),('follower',kick+b*lam)]:
                        assert abs(v[k]-t)<2e-5,lines[0]
    return peaks

summary={}
for m in ('float','double'):
    trace,proof=validate(run('tgs_observed',m,'all','--trace'),True)
    replay,replay_proof=validate(run('tgs_pairs',m,'all','--trace'),False)
    assert proof==replay_proof and [r[:-2] for r in trace]==[r[:-2] for r in replay]
    peaks=check_proof(proof)
    for suffix,rows in (('',trace),('-stock',replay)):
        with (dest/(m+suffix+'.tsv')).open('w') as f:
            print(*header.split(),sep='\t',file=f)
            for row in rows:print(*row,sep='\t',file=f)
    (dest/(m+'-proof.log')).write_text('\n'.join(proof)+'\n')
    controls=run('tgs_observed',m,'negative')
    (dest/(m+'-controls.log')).write_text('\n'.join(controls)+'\n')
    assert len(controls)==3 and metrics(controls[0])['groups']>0
    assert metrics(controls[1])['joints']==1 and metrics(controls[1])['bulletJointRows']==3
    assert metrics(controls[2])['contacts']==1 and metrics(controls[2])['bulletContactRows']>0
    sums={key:sum(int(r[i]) for r in trace) for i,key in enumerate(header.split()) if 5<=i<=15}
    assert sums['manifolds']==520 and sums['normals']==520 and sums['tangents']==1040
    summary[m]=dict(routes=len(keys),observed=len(trace),stock=len(replay),totals=sums,
        peakGeometricPhase=peaks[0],peakAfterDisturbance=peaks[1],peakCorrectedResidual=peaks[2],
        controls=['ordinary_si','bullet_joint','bullet_contact'],per_case_steps=steps)
    print(f"{m}: PASS {len(keys)} combinations, {len(trace)} observed + {len(replay)} stock steps, "
          f"{sums['actual1D']} joint rows, 520 normal + 1040 PATCH rows, zero SI inputs/rows and scene fallbacks")
(dest/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
