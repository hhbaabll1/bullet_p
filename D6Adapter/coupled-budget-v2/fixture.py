import os,shlex,sys,hashlib,difflib,subprocess as sp,concurrent.futures
from pathlib import Path
assert __debug__
A,S,W,R=[Path(os.environ[x]) for x in 'A S W R'.split()]
kind=sys.argv[1]
assert kind in ['release','san']
i=W/kind/'install'
q=W/kind/'budget'
out=R/('budget-'+kind)
for d in [q,out]:d.mkdir(exist_ok=True)
source=A/'host-cost-pgs-v2/fixture.cpp'
assert hashlib.sha256(source.read_bytes()).hexdigest()=='927e754c3ca11088961b7b2c9240660d29e58aae62783ce50f573c8175d390e1'
assert source.read_bytes()==(A/'performance-v2/routes/fixture.cpp').read_bytes()
t=source.read_text()
def edit(a,b):
    global t
    assert t.count(a)==1,a
    t=t.replace(a,b)
edit('#include <algorithm>','#include <algorithm>\n#include <d6block/solve.hpp>\n#include <optional>\n#include <cstdlib>')
edit('    w.setGravity(zero);','''    std::optional<d6block::Scope> guard;
    if(std::getenv("D6_ENABLE_BLOCK"))guard.emplace(w);
    int checks=0;
    double worst=0;
    w.setGravity(zero);''')
edit('            stats.d6=','''            if(guard && route==3){
                double p=r.pointForce.m_appliedForceBodyB.x(),f=r.fixed.getPhysXTgsFeedback().m_forceB.x();
                worst=std::max({worst,std::abs(p-2*sign),std::abs(f-5*sign),std::abs(force-6*sign)});
                ++checks;
            }
            stats.d6=''')
edit('    rusage usage{};',r'''    if(guard){
        auto a=guard->counts;
        std::fprintf(stderr,"counts %llu %llu %llu %llu %llu %llu %llu %d %.17g\n",
           (unsigned long long)a.steps,(unsigned long long)a.blocks,(unsigned long long)a.siRows,
           (unsigned long long)a.tgsRows,(unsigned long long)a.positionVisits,(unsigned long long)a.velocityVisits,
           (unsigned long long)a.restores,checks,worst);
    }
    rusage usage{};''')
def compile(name,text):
    cpp=q/(name+'.cpp')
    cpp.write_text(text)
    (out/(name+'.diff')).write_text(''.join(difflib.unified_diff(source.read_text().splitlines(True),text.splitlines(True),'original.cpp',cpp.name)))
    def build(p):
        flags=['-DBT_USE_DOUBLE_PRECISION','-DD6_HOST_BYTES=8'] if p=='double' else ['-DD6_HOST_BYTES=4']
        if kind=='san':flags+=['-O1','-g1','-fsanitize=address,undefined','-fno-sanitize-recover=all','-fno-omit-frame-pointer','-no-pie']
        lib=[i/f'lib/libD6BuildHost_{p}.a',i/f'host/lib/{p}/libBulletDynamics.a',i/f'host/lib/{p}/libBulletCollision.a',W/f'deps/build/native-complex-20261215/{p}/src/LinearMath/libLinearMath.a']
        cmd=list(map(str,['c++','-std=c++17','-O3','-DNDEBUG','-ffp-contract=off',*flags,'-pthread','-DCLIENT','-isystem',i/'include','-isystem',i/'host/include','-isystem',W/'deps/src',cpp,*lib,'-ldl','-o',q/(name+'-'+p)]))
        (out/(name+'-'+p+'.cmd')).write_text(shlex.join(cmd)+'\n')
        sp.run(cmd,check=True)
    with concurrent.futures.ThreadPoolExecutor(2) as ex:list(ex.map(build,['float','double']))
compile('fixture',t)
# A separate executable changes only the additional test scenes.
edit('    int checks=0;', '''    const int alt=std::atoi(std::getenv("D6_VARIANT"));
    const int axis=alt%3;
    const bool reverse=alt==1 || alt==3;
    btVector3 direction(0,0,0);direction[axis]=1;
    int checks=0;''')
start=t.index('        if(native){\n            r.point.enableFeedback')
end=t.index('        if(migrated){',start)
body=t[start:end]
edit(body,'        if(!reverse)addPoint();\n')
edit('        add(r.anchor);','''        auto addPoint=[&]{
'''+body+'''        };
        if(alt<=3){
            r.a.setMassProps(btScalar(.75+.25*i),unit);
            r.b.setMassProps(btScalar(1.25+.5*i),unit);
            r.c.setMassProps(btScalar(3.5-.25*i),unit);
        }
        if(alt==4)r.point.setParam(BT_CONSTRAINT_CFM,btScalar(.03));
        if(alt==5)r.point.m_setting.m_impulseClamp=btScalar(.008);
        if(alt==6)r.c.setMassProps(btScalar(1.e8),unit);
        add(r.anchor);''')
edit('        if(!policy){','        if(reverse)addPoint();\n        if(!policy){')
edit('d.m_motion[BT_CONSTRAINT_X]','d.m_motion[axis]')
edit('d.desc.axis[0]','d.desc.axis[axis]')
edit('const int sign=(frame/8)%2?-1:1;','''const int sign=(frame/3)%2?-1:1;
        const btScalar fa=btScalar(sign*(.75+.03125*(frame%7)));
        const btScalar fb=btScalar(-sign*(1.25+.0625*(frame%5)));
        const btScalar fc=btScalar(-sign*(2.75+.125*(frame%11)));''')
for a,b in [('sign','fa'),('-2*sign','fb'),('-5*sign','fc')]:
    edit('btVector3('+a+',0,0)','direction*'+b)
t=t.replace('btVector3(1,0,0)','direction').replace('.x()','[axis]').replace('info.force[1][0]','info.force[1][axis]')
edit('std::abs(p-2*sign),std::abs(f-5*sign),std::abs(force-6*sign)','std::abs(p+fb),std::abs(f+fc),std::abs(force+fa+fb+fc)')
compile('variants',t)
