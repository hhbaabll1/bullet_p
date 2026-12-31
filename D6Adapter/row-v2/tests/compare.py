import sys,subprocess as sp
from pathlib import Path
ref,host,precision=sys.argv[1:]
def run(name,cmd):
    with Path(name+'.csv').open('wb') as out:sp.run([cmd],stdout=out,check=True)
    return Path(name+'.csv').read_bytes()
a=run('vector_'+precision,host)
if precision=='float':
    b=run('vector_reference',ref)
    if a!=b:
        for i,(x,y) in enumerate(zip(a.splitlines(),b.splitlines())):
            if x!=y:print(i,x,y);break
        raise RuntimeError('FP32 mismatch')
    print("MATCH independent FP32 hex output")
print(precision,len(a.splitlines()),"lines")
