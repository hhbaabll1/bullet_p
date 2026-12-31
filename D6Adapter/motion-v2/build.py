"""Pinned standalone compilation. No writes to the input checkouts."""
import sys,os,subprocess as sp,shlex,hashlib,json
from pathlib import Path
A,S,W,R,H,U=[Path(os.environ[x]) for x in 'ASWRHU']
D=A.parent/'D6/bullet/PhysX D6'
tag=sys.argv[1]
B=W/tag
L=R/tag
B.mkdir();L.mkdir()
def run(cmd,label):
    with (L/(label+'.cmd')).open('a') as f:print(shlex.join(map(str,cmd)),file=f)
    with (L/(label+'.build')).open('ab') as f:
        rc=sp.call(cmd,stdout=f,stderr=f,cwd=B)
    if rc:
        print(label,rc,flush=True)
        print('\n'.join(t for t in (L/(label+'.build')).read_text().splitlines() if 'error:' in t or 'undefined reference' in t or 'relocation' in t)[:1800])
        sys.exit(1)
def commands(flavor,name):
    f=H/'sse-probe'/(flavor+'-PhysXPGS'+name+'.log')
    c,l=[shlex.split(t) for t in f.read_text().splitlines()]
    assert c[0]==l[0]=='/usr/bin/c++' and len(c)>10
    c=c[:c.index('-o')]
    l=l[l.index('-Wl,--start-group'):]
    if flavor=='checked-sdk':
        root=A/'build/d6-param-step14-20261221-01/checked'
        l=[v.replace(str(A/'build'/H.name/'checked')+'/',str(root)+'/') for v in l]
    return c,l
def control():
    for fl in ('sdk','checked-sdk'):
        for name in ('ImmediateState-trajectory','VelocityOrigin-trajectory','NearSingular'):
            cc,ld=commands(fl,name)
            label=fl+'-PhysXPGS'+name
            orig=D/('PGS'+name.split('-')[0]+'Test.cpp')
            run(cc+[orig,'-o',label]+ld,label)
            r=sp.run([B/label]+(['--trajectory'] if '-' in name else []),cwd=B,capture_output=True)
            for suffix,data in [('.out',r.stdout),('.err',r.stderr)]:
                (L/(label+suffix)).write_bytes(data)
                old=H/'sse-probe'/(label+suffix)
                assert data==old.read_bytes(),(label,suffix)
            assert r.returncode==int('-' in name)
            print(label,r.returncode,r.stderr.splitlines()[-1],'MATCH',flush=True)
cc,ld=commands('sdk','NearSingular')
cc+=['-I'+str(S),'-I'+str(U/'include'),'-I'+str(A/'src'),'-I'+str(A/'construction-v2/src'),'-I'+str(D)]
san='san' in tag
if san:cc+=['-O1','-g1','-fsanitize=address,undefined','-fno-omit-frame-pointer','-fno-sanitize-recover=all']
def lib():
    # Same original sources, separate PIC objects. No Bullet world library.
    flags=cc+['-DD6_SOURCE_REVISION="c5565bdba89be4ca04ba24e51b066f710b6dd704"','-fvisibility=hidden','-fvisibility-inlines-hidden','-fPIC']
    parts=[S/'motion.cpp',A/'construction-v2/src/orientation.cpp']+[D/(name+'.cpp') for name in
        'PhysXJointPrep PhysXHardPrep PhysXLimitPrep PhysXLinear3Prep PhysXD6LockPrep PhysXD6LimitPrep PhysXD6DrivePrep PhysXRowResponse PhysXZeroRows PhysXPreprocess'.split()]
    # Only the opt-in SDK-compatible library uses ExtD6Joint's SIMD basis.
    original=D/'PhysXLinear3Prep.cpp'
    new=B/original.name
    src=original.read_text()
    pattern="const PxMat33 basis(ca.q);"
    assert src.count(pattern)==1
    new.write_text(src.replace(pattern,"const PxMat33Padded basis(ca.q);"))
    import difflib
    (L/'linear-basis.patch').write_text(''.join(difflib.unified_diff(src.splitlines(True),new.read_text().splitlines(True),'native','aligned')))
    parts[parts.index(original)]=new
    import concurrent.futures
    def build(f):
        run(flags+['-c',f,'-o',f.stem+'.o'],f.stem)
    with concurrent.futures.ThreadPoolExecutor(5) as p:list(p.map(build,parts))
    libraries=ld[:ld.index('-ldl')+1]
    run(flags+['-shared','-Wl,-z,defs','-Wl,--exclude-libs,ALL','-Wl,--version-script='+str(S/'motion.map'),'-Wl,-soname,libD6Motion.so.2','-o','libD6Motion.so.2']+[f.stem+'.o' for f in parts]+libraries,'shared')
    (B/'libD6Motion.so').symlink_to('libD6Motion.so.2')
    run(['nm','-D','--defined-only',B/'libD6Motion.so'],'exports')
def app(name):
    flags=cc+(['-no-pie','-fno-sanitize=vptr'] if san else [])
    if tag.startswith('scalar'):
        deps_scalar=[f.replace('/linux_all/','/d6/') for f in ld]
        flags=[f for f in flags if f not in ('-msse4.1','-DBT_USE_SSE','-DBT_ALLOW_SSE4','-mxsave','-mfma')]
    source=S/(name+'.cpp')
    if name=='native55' and tag.startswith('scalar'):
        # Scalar archives have no SSE introspection symbols. Change only the label.
        src=D/'PGSStoredImpulseOracleTest.cpp'
        old='native==getSSE2ConstraintRowSolverGeneric()?"sse2":native==getSSE4_1ConstraintRowSolverGeneric()?"sse4-fma3":'
        raw=src.read_text();assert raw.count(old)==1
        (B/src.name).write_text(raw.replace(old,''))
        flags.insert(1,'-I'+str(B))
    if name in ('native55','nearoriginal'):
        flags+=['-L'+str(U/'lib'),'-Wl,-rpath,'+str(U/'lib')]
        deps=['-lD6Original']
    else:
        flags+=['-L'+str(B),'-Wl,-rpath,$ORIGIN']
        deps=['-lD6Motion']
    run(flags+[source,'-o',name]+(deps_scalar if tag.startswith("scalar") else ld)+deps,name)
if __name__=='__main__':
    assert __debug__
    for part in sys.argv[2:]:
        if part=='control':control()
        elif part=='lib':lib()
        else:app(part)
