"""Replay the pinned SSE build, preserving raw SDK control failures separately."""
import difflib,hashlib,json,os,shlex,subprocess as sp,sys
from pathlib import Path
A,S,W,R=[Path(os.environ[k]) for k in ['A','S','W','R']]
H='d6-external-v2-step19-20261219-0319'
P=A/'results'/H/'sse-probe'
D=A.parent/'D6/bullet/PhysX D6'
raw=D/'PGSParameterNormalizationTest.cpp'
orig=raw.read_text()
if not __debug__:sys.exit(2)
def run(b,r):
    b.mkdir();r.mkdir()
    # Only the setters change. All original sample generators and assertions stay intact.
    edited=orig.replace('#include "ExtD6Joint.h"','#include "ExtD6Joint.h"\n#include "sdk.hpp"')
    for obj in ('ref.joint','joint'):
        for method in ('setLocalPose','setDrivePosition'):
            k=obj+'->'+method+'('
            assert edited.count(k)==(2 if obj=='joint' and method=='setLocalPose' else 1),k
            edited=edited.replace(k,'d6u::'+method+'(*'+obj+',')
    assert edited.count('int main()')==1
    edited=edited.replace('int main()','int originalMatrix()')
    (b/'guarded.cpp').write_text(edited)
    (r/'sdk-calls.patch').write_text(''.join(difflib.unified_diff(orig.splitlines(True),edited.splitlines(True),'raw','guarded')))
    results={}
    for flavor in ('sdk','checked-sdk'):
        file=P/(flavor+'-PhysXPGSParameterNormalization.log')
        commands=[shlex.split(s) for s in file.read_text().splitlines()]
        assert len(commands)==2 and all(c[0]=='/usr/bin/c++' for c in commands)
        compile,link=commands
        assert compile[-1]==str(raw)
        old=compile[compile.index('-o')+1]
        assert old in link
        for variant in ('raw','guarded'):
            key=flavor+'-'+variant
            binary=b/key
            obj=str(binary)+'.o'
            cc=compile[:]
            cc[cc.index('-o')+1]=obj
            if variant=='guarded':cc[-1:]=[str(S/'sdk_driver.cpp'),'-I'+str(S),'-I'+str(b)]
            ld=[arg.replace(str(A/'build'/H/'checked')+'/',str(W/'checked')+'/') for arg in link
                if not arg.startswith('-Wl,--dependency-file=')]
            ld[ld.index(old)]=obj
            ld[ld.index('-o')+1]=str(binary)
            (r/(key+'.commands')).write_text(shlex.join(cc)+'\n'+shlex.join(ld)+'\n')
            for cmd in (cc,ld):sp.run(cmd,cwd=b,check=True)
            x=sp.run([binary],capture_output=True,cwd=b)
            (r/(key+'.out')).write_bytes(x.stdout);(r/(key+'.err')).write_bytes(x.stderr)
            callbacks=x.stderr.count(b'exactly one parameter callback')
            getters=x.stderr.count(b'preserves getters')
            results[key]=dict(rc=x.returncode,callback_failures=callbacks,getter_failures=getters)
            print(key,results[key],x.stderr.splitlines()[-1:],flush=True)
            if key=='sdk-raw':
                assert x.returncode==1 and (callbacks,getters)==(17,11) and x.stderr.count(b"all and only mapped invalid SDK calls")==1
                assert x.stderr==(P/'sdk-PhysXPGSParameterNormalization.err').read_bytes()
            else:
                assert x.returncode==0 and b'checks=4103 failures=0' in x.stderr
                if variant=='guarded':assert b'D6U_GUARDED_GROUP_PASS' in x.stdout
    (r/'summary.json').write_text(json.dumps(results,indent=2)+'\n')
    (r/'source.sha256').write_text(hashlib.sha256(raw.read_bytes()).hexdigest()+'  '+str(raw)+'\n')
run(W/sys.argv[1],R/sys.argv[1])
