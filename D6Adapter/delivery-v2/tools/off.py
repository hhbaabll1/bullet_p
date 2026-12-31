"""Compare the untouched host, extension-free client and loaded-but-unused client."""
import sys,os,subprocess as sp,csv,hashlib,json,shutil,re
from pathlib import Path
W,U,R=map(Path,sys.argv[1:])
A=W.parents[1]
S=U/'sdk'
C=U/'clients'
H=W/R.name/'no plugins'
H.mkdir(parents=True)
R.mkdir()
def cmd(*args,cwd=H):
    return sp.check_output(args,cwd=cwd,text=True)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
for f in C.iterdir():
    if f.is_file():shutil.copyfile(f,R/f.name)
cmd('sha256sum','--quiet','-c','SHA256SUMS',cwd=S)
assert json.loads((S/'LINKS.json').read_text())=={str(x.relative_to(S)):os.readlink(x) for x in S.rglob('*') if x.is_symlink()}
assert all(x.resolve(strict=True).is_relative_to(S) for x in S.rglob('*') if x.is_symlink())
deps=[]
def inspect(p,name,kind):
    t=cmd('ldd',p)
    assert 'not found' not in t and '/physics/bullet_p/' not in t and '/physics/D6/' not in t
    sym=cmd('nm','-C','--defined-only',p)
    worlds=sym.count(' T btDiscreteDynamicsWorld::stepSimulation(')
    assert worlds==int(kind in ['closed','loaded','stock','worker']),(p,worlds)
    if p.name.startswith(('libD6Prep.','libD6Build.')):
        assert 'physxbridge::prepareD6Drive' in sym and 'TwoPhaseWorld::' not in sym,p
    elif kind!='worker':
        assert 'physxbridge::prepareD6Drive' not in sym and 'TwoPhaseWorld::' not in sym,p
    if kind in ['closed','stock']:
        assert 'libD6' not in t and not any(x in sym for x in ('d6x_host_query','d6x::','d6::')),p
    libs=cmd('readelf','--version-info',p)
    def version(key):
        found=re.findall(r'\b'+key+r'_([0-9.]+)',libs)
        return max(found,key=lambda s:list(map(int,s.split('.')))) if found else ''
    deps.append([name,kind,worlds,sha(p),version('GLIBC'),version('GLIBCXX'),' '.join(line.strip().split(' (0x')[0] for line in t.splitlines())])
def sig(p,plugin,route):
    a=cmd(p,plugin,str(route),'0','1').strip().split(',')
    assert len(a)>12 and int(a[0])==0 and float(a[7])>0
    return ','.join(a[:11])
for f in (S/'batch/install/lib').iterdir():
    if f.is_file() and not f.is_symlink() and f.read_bytes()[:4]==b'\x7fELF':
        inspect(f,f.name,'worker' if '.so' not in f.name else 'runtime')
rows=[]
for p,n in [('float',4),('double',8)]:
    stock=H/('stock_'+p)
    lib=A/'build/step01-20261215-122702-3tByYx'/('host-'+p)/'src'
    cmd('c++','-std=c++17','-O3','-DNDEBUG','-ffp-contract=off','-DD6_HOST_BYTES='+str(n),*(['-DBT_USE_DOUBLE_PRECISION'] if n==8 else []),
        '-isystem',S/'deps/src',S/'client/routes.cpp',*[lib/k/('lib'+k+'.a') for k in ('BulletDynamics','BulletCollision','LinearMath')],'-ldl','-pthread','-o',stock)
    inspect(stock,stock.name,'stock')
    base=[sig(stock,'-',i) for i in range(1,5)]
    for config in ['tree','public2']:
        b=C/config
        plugin=S/config/'install/lib/libD6Build.so.2.0.0'
        if n==4:
            inspect(plugin,config+'/'+plugin.name,'runtime')
            audit=[b/'compile_commands.json',*b.rglob('link.txt'),*b.rglob('*.o.d')]
            assert len(audit)>20
            for f in audit:
                text=f.read_text().replace('\\ ',' ')
                for key in ['/physics/bullet_p/','/physics/D6/',str(W/'tree')+'/',str(W/'public2')+'/',str(W/'batch')+'/']:
                    assert key not in text,(f,key)
            print(config,'dependency files checked',len(audit))
        closed=H/(config+'_'+p)
        shutil.copy2(b/('closed_'+p),closed)
        loaded=b/('routes_'+p)
        for f,kind in [(closed,'closed'),(loaded,'loaded'),(b/('mixed_'+p),'loaded')]:
            inspect(f,config+'/'+f.name,kind)
        for i,label in enumerate(('1','2','3A','3B'),1):
            a,b0= sig(closed,'-',i),sig(loaded,plugin,i)
            rows.append([config,p,label,base[i-1],a,b0,int(a==base[i-1]),int(b0==base[i-1])])
            print(config,p,label,a==base[i-1],b0==base[i-1],flush=True)
assert not list(H.glob('*.so*'))
for name,header,records in [('compare','config precision route stock closed loaded equal_closed equal_loaded',rows),('dependencies','program kind host_worlds sha256 GLIBC GLIBCXX dynamic',deps)]:
    with (R/(name+'.csv')).open('x') as f:
        w=csv.writer(f);w.writerow(header.split());w.writerows(records)
assert len(rows)==16 and all(a[-2:]==[1,1] for a in rows)
print('OFF PASS')
