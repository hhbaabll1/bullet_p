"""Unmodified input, direct FP32 runner, comparator and metadata from grid10."""
from pathlib import Path
import os,sys
G,S,N,W,R=[Path(os.environ[k]) for k in 'G S N W R'.split()]
tag=sys.argv[1] if len(sys.argv)>1 else 'island32'
assert tag in ('island32','default','grid32','relative64')
branch=tag=='island32'
if not (W/'final').exists():(W/'final').symlink_to(W/'release')
def sub(src,k,v):
    assert src.count(k)==1,k
    return src.replace(k,v)
x=(G/'grid10.py').read_text()
x=sub(x,"in ('default','relative64','grid32')","in ('default','relative64','grid32','island32')")
if branch:
    x=sub(x,"(['source32'] if flavour=='default' else [])+['mixed64','host64']","['source32']")
    x=sub(x,'    temp=w/',"""    x=x.replace("        metrics = compare(*pair, n)",'''        metrics = compare(*pair, n)
            if 'D6_SAVE' in env:
                for lab,entry in zip(('reference','test'),pair):
                    (Path(env['D6_SAVE'])/(lab+str(i)+'.bin')).write_bytes(entry[0])
            values=[memoryview(item[0]).cast('d') for item in pair]
            found=[]
            for frame in range(40):
                offset=frame*(25*n+13)
                for body in range(1,n+1):
                    for j in range(9):
                        k=offset+body*13+j
                        if values[0][k]!=values[1][k]:
                            found.append((frame+1,body,j,values[0][k],values[1][k]))
            with (dest/'components.csv').open('a') as stream:
                wr=csv.writer(stream)
                if not i:wr.writerow(['index','count','x','y','z','v','spin','frame','body','component','reference','actual'])
                wr.writerow([i,len(found),*[sum(t[2]==k for t in found) for k in (0,3,6)],sum(t[2]%3==1 for t in found),sum(t[2]%3==2 for t in found),*(found[0] if found else [0]*5)])
        '''.rstrip())
    assert "components.csv" in x
    temp=w/""")
sys.argv=['grid10',str(W),str(R),tag]
exec(compile(x,str(G/'grid10.py'),'exec'))
