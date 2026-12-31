"""Enable 22.3 + 22.4 + 22.5 at once; reverse actual Bullet/D6/Fixed registration."""
import csv,shlex,subprocess as sp,os
from pathlib import Path
assert __debug__
W,R=[Path(os.environ[k]) for k in ('W','R')]
q=W/'release/budget'
out=R/'budget-release'
s=(q/'combo.cpp').read_text()
def edit(a,b):
    global s
    assert s.count(a)==1,a
    s=s.replace(a,b)
edit('#include <d6space/origin.hpp>','#include <d6space/origin.hpp>\n#include <d6order/scope.hpp>')
start=s.index('        if(native){\n            r.point.enableFeedback')
end=s.index('        ++i;',start)
peers=s[start:end]
edit(peers,'''        auto* external=w.getConstraint(w.getNumConstraints()-1);
        keys.push_back({external,3u*i+1});
        keys.push_back({&r.point,3u*i+2});
        keys.push_back({&r.fixed,3u*i+3});
        if(!reverse)addPeers();
        REQUIRE(w.getConstraint(3*i+(reverse?2:0))==external);
''')
edit('        if(!policy){','''        auto addPeers=[&]{
'''+peers+'''        };
        if(reverse)addPeers();
        if(!policy){''')
edit('    int i=0;', '''    std::vector<d6order::Key> keys;
    const bool reverse=std::atoi(std::getenv("D6_REVERSE"))!=0;
    int i=0;''')
edit('    Stats stats;', '''    if(reverse)std::reverse(keys.begin(),keys.end());
    std::optional<d6order::Scope> order;
    order.emplace(w,keys);
    Stats stats;''')
edit('    REQUIRE((!native','''    REQUIRE(order->counts.stale==0 && order->counts.mixed==Frames);
    order.reset();
    REQUIRE((!native''')
(q/'joined.cpp').write_text(s)
f=(out/'joined.csv').open('w')
print('precision,mode,dx,frames,hash,peak_x,gap,peak_v,point,fixed,d6',file=f)
for p in ('double','float'):
    cmd=shlex.split((out/f'fixture-{p}.cmd').read_text())
    cmd[cmd.index(str(q/'fixture.cpp'))]=str(q/'joined.cpp')
    cmd[-1]=str(q/('joined-'+p))
    sp.run(cmd,check=True)
    for m in range(4):
        for dx in (0,2048,-2048,1048576,-1048576):
            for rev in (0,1):
                v=sp.run([cmd[-1],W/'release/install/lib/libD6Build.so.2','3',str(m),'2'],capture_output=True,text=True,
                     env=dict(os.environ,D6_ENABLE_BLOCK='1',D6_DISTANCE=str(dx),D6_REVERSE=str(rev)))
                assert v.returncode==0,v.stderr
                a,b=list(csv.reader(v.stdout.splitlines()))
                assert a[1:11]==b[1:11] and a[8:11]==['32','48','6']
                assert int(v.stderr.splitlines()[0].split()[2])==(640 if m==3 else 320)
                assert float(a[2])<=1e-4 and float(a[3])<=1e-4 and float(a[4])<=.005
                if not rev:ref=a[1:11],v.stderr
                else:assert (a[1:11],v.stderr)==ref
            print(p,m,dx,40,*a[1:8],sep=',',file=f)
print('40 matched registration pairs, 8 islands, 22.3 + 22.4 + 22.5 PASS')
