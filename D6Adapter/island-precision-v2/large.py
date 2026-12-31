"""Use the pinned 6-DoF benchmark and independently measured anchors and motion."""
from pathlib import Path
import os, sys
G,S,W,R=[Path(os.environ[k]) for k in ('G','S','W','R')]
if not (W/'final').exists():(W/'final').symlink_to(W/'release')
def sub(x,a,b):
    assert x.count(a)==1,a
    return x.replace(a,b)
x=(G/'large10.py').read_text()
x=sub(x,"['default','relative64','grid32'][k]","{1:'relative64',4:'island32'}[k]")
x=sub(x,'[(1,0),*itertools.product((2,3),(0,1,2))]','[(1,4),(2,1),(3,1)]')
x=sub(x,"x+=(Path(__file__).parent/'measure.inc').read_text()",'''x+=measure''')
measure=(G/'measure.inc').read_text()
measure=sub(measure,'if(spatialMode!=D6Z_GRID32){','if(spatialMode==D6Z_RELATIVE64){')
measure=sub(measure,'if(spatialMode==D6Z_GRID32){','''if(spatialMode==D6Z_ISLAND32){
                        REQUIRE_FP(z.position_bytes==4 && b.bytes==4);''')
measure=sub(measure,'const Body l(a,i),r(b,i);','''const Body l(a,i),r(b,i);
                if(!prefix && spatialMode==D6Z_ISLAND32 && (l.pos-r.pos).peak()!=0){
                    if(!position)std::fprintf(stderr,"XYZ diff n=%d chain=%d f=%d i=%d max=%.15Lg\\n",n,chain,k+1,i,(l.pos-r.pos).peak());
                }''')
sys.argv=['large10',str(W),str(R),'extended']
exec(compile(x,str(G/'large10.py'),'exec'))
