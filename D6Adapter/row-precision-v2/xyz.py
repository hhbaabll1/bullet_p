"""Add measurement only to the frozen Step 1-3 original probe, in a new build tree."""
import hashlib,subprocess as sp,sys,shlex,csv,difflib,os
from pathlib import Path
if not __debug__:raise RuntimeError('assertions required')
w,r=map(lambda x:Path(x).resolve(),sys.argv[1:3])
src=Path(__file__).resolve().parent
a=Path('/home/ai/wangky/physics/D6Adapter')
tag='d6-fp64-audit-01-03-20261219-1319/trace'
old=a/'build'/tag
oracle=a/'results'/tag
out=r/'xyz'
work=w/'xyz'
work.mkdir()
out.mkdir()
for p,h in [(old/'source_main.cpp','b80bf1198d076ed69b7d37a7a5fc31384deea2d0286331b819b014c7a2ea4d88'),
            (old/'source_kernel.cpp','b7879fa13768cfa89bd2a81a798b33a2ca42a0cfccb569600217406ba325ea19'),
            (oracle/'commands.log','10bd7a11ed1e952cac187a7424707f0e3d43f7e46a465c1180659c7e69436338')]:
    assert hashlib.sha256(p.read_bytes()).hexdigest()==h,p
x=(old/'source_kernel.cpp').read_text()
first='    const auto a0=bodyA.internalGetDeltaLinearVelocity().x()'
second='        const double v[]={double(c.m_contactNormal1.x()),'
assert x.count(first)==x.count(second)==1
z=x.replace(first,'''    const btVector3 linA=bodyA.internalGetDeltaLinearVelocity(),angA=bodyA.internalGetDeltaAngularVelocity();
    const btVector3 linB=bodyB.internalGetDeltaLinearVelocity(),angB=bodyB.internalGetDeltaAngularVelocity();
'''+first).replace(second,r'''        static FILE* xyz=std::fopen("xyz.bin","wb");
        auto put=[](float num){if(!xyz || std::fwrite(&num,4,1,xyz)!=1)std::abort();};
        auto vec=[&](const btVector3& v){for(int d=0;d<3;++d)put(v[d]);};
        put(float((bodyA.m_originalBody?1:0)|(bodyB.m_originalBody?2:0)));
        put(previous);put(c.m_rhs);put(c.m_cfm);put(c.m_jacDiagABInv);put(c.m_lowerLimit);put(c.m_upperLimit);
        for(int k=0;k<2;++k){
            auto& b=k?bodyB:bodyA;
            vec(k?c.m_contactNormal2:c.m_contactNormal1);vec(k?c.m_relpos2CrossNormal:c.m_relpos1CrossNormal);
            vec(b.internalGetInvMass());vec(k?c.m_angularComponentB:c.m_angularComponentA);
            vec(b.m_originalBody?b.m_linearFactor:btVector3(1,1,1));
            vec(b.m_originalBody?b.m_angularFactor:btVector3(1,1,1));
            vec(k?linB:linA);vec(k?angB:angA);
        }
        put(begin);put(deltaVel1Dotn);put(deltaVel2Dotn);put(mulA);put(subA);put(mulB);
        put(raw);put(sum);put(btScalar(c.m_appliedImpulse));put(deltaImpulse);put(btScalar(c.m_appliedImpulse)-previous);
        put(btScalar(deltaImpulse*(1./c.m_jacDiagABInv)));
        vec(bodyA.internalGetDeltaLinearVelocity());vec(bodyA.internalGetDeltaAngularVelocity());
        vec(bodyB.internalGetDeltaLinearVelocity());vec(bodyB.internalGetDeltaAngularVelocity());
'''+second)
(work/'source_kernel.cpp').write_text(z)
(out/'measurement.patch').write_text(''.join(difflib.unified_diff(x.splitlines(True),z.splitlines(True),'old','xyz')))
(work/'source_main.cpp').write_bytes((old/'source_main.cpp').read_bytes())
os.environ.pop('FP_CONTROL',None)
def run(*args):sp.run(args,cwd=work,check=True,stdout=sp.DEVNULL)
for cmd in (oracle/'commands.log').read_text().splitlines()[:3]:
    argv=shlex.split(cmd.replace(str(old),str(work)))
    assert argv[0]=='c++' and Path(argv[argv.index('-o')+1]).parent==work
    run(*argv)
run(work/'source.probe')
ref=list(csv.reader((oracle/'source.ops.csv').open()))[1:]
obs=list(csv.reader((work/'steps.csv').open()))
assert len(ref)==len(obs)==2240 and ref==obs
assert (work/'xyz.bin').stat().st_size==2240*79*4
(out/'xyz.bin').write_bytes((work/'xyz.bin').read_bytes())
(work/'CMakeLists.txt').write_text('''cmake_minimum_required(VERSION 3.21)
project(OriginalXYZ LANGUAGES CXX)
find_package(D6Construction 2 CONFIG REQUIRED)
foreach(p float double)
  add_executable(xyz_${p} "'''+str(src/'fp6xyz.cpp')+'''")
  target_link_libraries(xyz_${p} PRIVATE D6B::Host_${p})
endforeach()
''')
for kind in ['final','public2']:
    path=w/kind/'install'
    run('cmake','-S',work,'-B',work/kind,'-DCMAKE_BUILD_TYPE=Release','-DCMAKE_PREFIX_PATH='+str(path))
    run('cmake','--build',work/kind,'-j2')
    for p in ['float','double']:
        sp.run([work/kind/('xyz_'+p),path/'lib/libD6Build.so.2',out/'xyz.bin'],cwd=work,check=True)
