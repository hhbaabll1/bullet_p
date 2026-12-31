"""Use the original Step 19/20 protocols. Alter only the opt-in factory and instrumentation."""
from pathlib import Path
import subprocess as sp, sys, json, hashlib, csv, struct
if not __debug__:raise RuntimeError('validation requires assertions')
a=Path('/home/ai/wangky/physics/D6Adapter')
e=a/'response-v2'
w,r=map(lambda s:Path(s).resolve(),sys.argv[1:3])
job=sys.argv[3]
assert job in ('grids','phases')
sp.run(['sha256sum','--quiet','-c','SOURCE.sha256'],cwd=e,check=True)
old=a/'results/d6-fp64-audit-01-03-20261219-1319/trace'
def eq(p,q):
    assert p.read_bytes()==q.read_bytes(),(p,q)
def run(p,args):
    return sp.run([sys.executable,'-B',p,*args]).returncode
injection=r"""
def instrument(key,repl):
    global x
    assert x.count(key)==1,key
    x=x.replace(key,repl)
instrument('#include <d6t/host.h>','#include <d6h/host.h>')
instrument('D6THostV2 phases{};', 'D6THostV2 phases{}; D6HHostV2 precise{};')
instrument('OK(phases.step(', 'OK(precise.step(')
instrument('    OK(api.extension(advanced,D6T_EXT_HOST', '    OK(api.extension(advanced,D6H_EXT_HOST,D6H_ABI_V2,sizeof precise,&precise));\n    OK(api.extension(advanced,D6T_EXT_HOST')
instrument('FILE *stages=nullptr;', 'FILE *stages=nullptr; FILE* ops=nullptr;')
instrument('CHECK(argc==3);','CHECK(argc==3 || argc==4); if(argc==4){ops=std::fopen(argv[3],"wx");CHECK(ops);}')
instrument('    D6XStepV2 step{', '    if(ops && r==TwoPhase)OK(effective.capture(w,j,100));\n    D6XStepV2 step{')
instrument('                D6TTraceV2 tr{};',r'''
                if(ops)for(unsigned idx=0;idx<n*5;++idx){
                    D6JSampleV2 t{};
                    OK(effective.read(w,j,idx,&t,sizeof t));
                    CHECK(t.total==n*5 && t.recorded==t.total && t.index==idx);
                    const auto& i=t.input;
                    const auto& y=t.result;
                    D6JResultV2 v{};
                    OK(effective.evaluate(&i,sizeof i,&v,sizeof v));
                    CHECK(!std::memcmp(&v,&y,sizeof v));
                    std::fprintf(ops,"%s,%d,%u,%u,%u,%u",c.name,frame,idx,t.call+1,t.row,i.mode);
                    for(double z : {i.linear[0][0],i.linear[1][0],i.angular[0][0],i.angular[1][0],
                        i.inv_mass[0][0],i.inv_mass[1][0],i.inverse_diagonal,i.rhs,i.cfm,i.lower,i.upper,
                        i.delta_linear[0][0],i.delta_linear[1][0],i.delta_angular[0][0],i.delta_angular[1][0],i.previous,
                        y.begin,y.dot[0],y.dot[1],y.mul[0],y.sub_a,y.mul[1],y.raw,y.candidate,y.stored,y.applied,
                        y.stored_delta,y.new_linear[0][0],y.new_linear[1][0],y.new_angular[0][0],y.new_angular[1][0]})
                        std::fprintf(ops,",%.17g",z);
                    std::fputc('\n',ops);
                }
                D6TTraceV2 tr{};''')
instrument('CHECK(!std::ferror(stages)', 'if(ops)CHECK(!std::ferror(ops) && !std::fclose(ops));\n    CHECK(!std::ferror(stages)')
"""
extra=r"""
with (out/'captured.csv').open('x') as f,(out/'captured.log').open('x') as log:
    run(work/'bin/live_native',inst/'lib/libD6Build.so.2',out/'captured.phase.csv',out/'ops.data',stdout=f,stderr=log)
"""
def compare(folder):
    eq(folder/'double.csv',folder/'captured.csv')
    eq(folder/'double.phase.csv',folder/'captured.phase.csv')
    orig=list(csv.DictReader((old/'source.ops.csv').open()))
    names=list(orig[0])
    data=list(csv.DictReader((folder/'ops.data').open(),fieldnames=names))
    assert len(data)==len(orig)==2240
    with (folder/'ops.csv').open('x') as f:
        writer=csv.DictWriter(f,fieldnames=names)
        writer.writeheader()
        writer.writerows(data)
    counts={k:0 for k in names[6:]}
    first={}
    for u,v in zip(orig,data):
        assert all(u[k]==v[k] for k in names[:3])
        for k in counts:
            if float(u[k])!=float(v[k]):
                counts[k]+=1
                first.setdefault(u['case'],[u['frame'],u['seq'],k,u[k],v[k]])
    (folder/'ops.json').write_text(json.dumps(dict(samples=len(data),different=counts,first=first),indent=2)+'\n')
if job=='phases':
    assert run(e/'native.py',[w,r])==0
    for f in ['double.csv','double.phase.csv','summary.json']:
        eq(r/'native'/f,a/'results/d6-fp64-step05-20261219-2123/native'/f)
for label in ['source32','mixed64','host64']:
    profile='D6J_'+label.upper()
    script='native.py' if job=='phases' else 'fp5matrix.py'
    x=(e/script).read_text()
    for key,new in [('d6e/host.h','d6j/host.h'),('D6EHostV2','D6JHostV2'),('D6E_EXT_HOST','D6J_EXT_HOST'),
                    ('D6E_ABI_V2','D6J_ABI_V2'),('D6E_NATIVE',profile)]:
        assert key in x or (job=="grids" and key=="D6E_ABI_V2"),key
        x=x.replace(key,new)
    if job=='phases':
        x=x.replace("w/'live-native'",f"w/'live-{label}'").replace("out=r/'native'",f"out=r/'{label}'")
        x=x.replace("('native',out)",f"('{label}',out)").replace("(work/'live.cpp').write_text(x)",injection+"\n(work/'live.cpp').write_text(x)")+extra
    tmp=w/(job+'-'+label+'.py')
    tmp.write_text(x)
    if job=='phases':
        assert run(tmp,[w,r])==0
        compare(r/label)
    else:
        dest=r/(label+'-grid')
        rc=run(tmp,[w/'final/install',dest])
        assert rc in (0,1)
        (dest/'grid.rc').write_text(str(rc)+'\n')
        summary=json.loads((dest/'summary.json').read_text())
        assert rc==int(not summary['accepted'])
print('PASS',job,'execution, see individual numerical verdicts')
