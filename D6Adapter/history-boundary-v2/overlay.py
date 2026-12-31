"""Generate only a private history workspace; the frozen sources stay immutable."""
from pathlib import Path
import sys,shutil,re,subprocess,difflib
S=Path(__file__).resolve().parent
A=S.parent
root=Path(sys.argv[1]).resolve()
mode=sys.argv[2]
assert __debug__ and mode in ('scalar','simd','checked') and root.parent==A/'build' and root.name.startswith('d6-history-step19-')
o=root/(mode+'-base')
w=root/(mode+'-src')
for n in ['history-v2','recovery-boundary-v2']:
    subprocess.run(['sha256sum','--quiet','-c','SOURCE.sha256'],cwd=A/n,check=True)
if not o.exists():subprocess.run([sys.executable,'-B',A/'recovery-boundary-v2/worker.py',o,mode],check=True)
assert o.resolve()==o and w.resolve()==w
shutil.copytree(A/'history-v2',w,dirs_exist_ok=True,ignore=shutil.ignore_patterns('SOURCE.sha256'))
(w/'include/d6hf').mkdir(exist_ok=True)
shutil.copyfile(S/'fallback.h',w/'include/d6hf/fallback.h')
e=w/'extra';e.mkdir(exist_ok=True)
for p in [*S.glob('*.inc'),*S.glob('*.cpp'),S/'extra.cmake']:shutil.copyfile(p,e/p.name)
def sub(t,x,y):
    assert t.count(x)==1,(x,t.count(x))
    return t.replace(x,y)
patch=[]
def emit(name,t):
    p=w/name
    patch.extend(difflib.unified_diff(p.read_text().splitlines(True),t.splitlines(True),'history-v2/'+name,'private/'+name))
    if not p.exists() or p.read_text()!=t:p.write_text(t)
def between(t,a,b,insert):
    start=t.index(a);return t[:start]+insert+t[t.index(b,start):]
t=(w/'src/extend.py').read_text()
t=between(t,"    ('if(id!=D6X_EXT_ORIGINAL)'","    ('    const D6XOriginalV2 table", """    ('if(id!=D6OC_EXT_CACHE &&','if(id!=D6H_EXT_HISTORY && id!=D6HF_EXT_FALLBACK && id!=D6OC_EXT_CACHE &&'),
    ('if(size!=(id==D6OC_EXT_CACHE?', 'if(size!=(id==D6HF_EXT_FALLBACK?sizeof(D6HFApiV2):id==D6H_EXT_HISTORY?sizeof(D6HApiV2):id==D6OC_EXT_CACHE?'),
""")
t=between(t,"    ('try { r.rc=scene.run(c,r); }'","    ('    void configure",'''    ('            r.rc=scene.run(c,r);',"""            if(!scene){
                if(c.op!=wire::Open)return 2;
                scene=std::make_unique<Scene>(c.options);
            }
            r.rc=scene->run(c,r);"""),
''')
t=between(t,"    ('        s.requested=world.stepSimulation","    ('        case GetWorld:",'')
t=sub(t,"(out/'history.patch').write_text(''.join(patch))",(S/'extend.inc').read_text())
emit('src/extend.py',t)
t=(w/'src/history.hpp').read_text()
t=sub(t,'struct Observer final', (S/'journal.inc').read_text()+'struct Observer final')
t=sub(t,'    D6HOptions opt;', '    D6HOptions opt;\n    Journal journal;\n    Record* live=nullptr;')
t=sub(t,'if(opt.capture)m.begin(A,b,x,lo,hi,dep);','if(opt.capture)try{m.begin(A,b,x,lo,hi,dep);}catch(const std::bad_alloc&){m.n=0;}')
t=sub(t,'        if(opt.capture)m.end(x);',(S/'backend.inc').read_text()+'        if(opt.capture)m.end(x);')
t=between(t,'    bool solveMLCP(const btContactSolverInfo& info) override','public:\n    Matrix(', (S/'matrix.inc').read_text())
t=sub(t,'        observer.clear();','        observer.clear();observer.live=nullptr;observer.journal.start(observer.opt);')
emit('src/history.hpp',t)
c=(w/'CMakeLists.txt').read_text()
c=sub(c,'set(O "${A}/original-v2")','set(O "'+str(o)+'")')
c=sub(c,'include/d6h/history.h src/extend.py)', 'include/d6h/history.h include/d6hf/fallback.h src/extend.py src/history.hpp)')
c=sub(c,'set(layout "")','file(SHA256 "${O}/src/protocol.hpp" layout)')
if mode=='simd':
    for line in (A/'motion-v2/simd.sha256').read_text().splitlines():
        digest,name=line.split()
        c,n=re.subn(r'archive\('+re.escape(name)+r' [0-9a-f]{64}\)',f'archive({name} {digest})',c)
        assert n==1
    c=sub(c,'# Use exactly', 'target_compile_options(original INTERFACE -includeimmintrin.h -msse4.1 -DBT_USE_SSE -DBT_ALLOW_SSE4 -mxsave -mfma)\n# Use exactly')
    app='apps/CMakeLists.txt'
    emit(app,sub((w/app).read_text(),'448822b3874407aea4e898fc6ae938084da9e0e07d63745c964d79e24edcc99d',
                 'b357a4b97b7562976e4d5e47304e20eccd17b7e732aa9275242d80a98232809c'))
    snippet=w/'suites/CMakeLists.txt'
    raw=sub(snippet.read_text(),'target_compile_options(${t} PRIVATE -ffp-contract=off','target_compile_options(${t} PRIVATE -includeimmintrin.h -msse4.1 -DBT_USE_SSE -DBT_ALLOW_SSE4 -mxsave -mfma -ffp-contract=off')
    emit('suites/CMakeLists.txt',raw)
emit('CMakeLists.txt',c+'\ninclude("${CMAKE_CURRENT_SOURCE_DIR}/extra/extra.cmake")\n')
(root/(mode+'-adapter.patch')).write_text(''.join(patch))
