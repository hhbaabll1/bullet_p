from pathlib import Path
import sys

def sub(s,a,b):
    if s.count(a)!=1:raise ValueError(a)
    return s.replace(a,b)
def insert(s,k,text):return sub(s,k,text+k)
def between(s,a,b):return s[s.index(a):s.index(b,s.index(a))]

# Extend the frozen mode-one harness, keeping its unmodified SDK input.
def limits(s):
    s=s[:s.index('// Rotating fixture:')]+'}\n'+s[s.index('int main('):]
    s=sub(s,between(s,'    for(path=0;path<3;++path)for(auto erp:', '    OK(api.release(session))'),'    CHECK(rows==1152);\n')
    s=sub(s,'#include <d6m/host.h>', '#include <d6i/host.h>\n#include <BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h>')
    s=sub(s,'4,2,D6T_NATIVE,0','4,2,unsigned(D6T_NATIVE)|unsigned(D6T_INTERLEAVED),0')
    s=insert(s,'    if(path==2)f.o.flags|=D6T_RESTART;', '''    // C also owns the TGS prismatic. The D6 bodies keep translation-only inertia.
    f.c.setMassProps(1,one);f.c.updateInertiaTensor();
    btPhysXPrismaticConstraint slide(ident,f.c,ident);
    OK(d6::addPhysXTGS(f.world,slide,true));
    f.world.setTgsIterations(4,2);
''')
    s=sub(s,'    f.world.removeConstraint(&guide);','    f.world.removeConstraint(&slide);f.world.removeConstraint(&guide);')
    s=sub(s,'if(e.kind!=BT_HOOK_BEFORE || e.iteration)return true;', 'if(e.backend!=BT_HOOK_SI || e.kind!=BT_HOOK_BEFORE || (e.iteration && e.iteration!=4))return true;')
    s=sub(s,'watch.seen==(path?2:1)','watch.seen==2 && f.world.getInterleavedIterationCount()==6')
    s=sub(s,'const int start=path?1:0;', 'const int start=1;')
    s=sub(s,'POLICY PASS limits=%u max_dx=%.9g max_dv=%.9g topology=%u rejected=%u\\n",rows,maxX,maxV,changes,guards',
         'CROSS LIMITS PASS samples=%u max_dx=%.9g max_dv=%.9g\\n",rows,maxX,maxV')
    s=sub(s,'return {&x==native?1u:2u,unsigned(i+1)};', 'return {uint64_t(uintptr_t(&x)),unsigned(i+1)};')
    s=sub(s,'if(r.key.owner==1)','if(r.key.owner==uint64_t(uintptr_t(native)))')
    s=sub(s,'int seen=0;', 'int seen=0;bool tgsLoaded=false;')
    s=insert(s,'        if(e.backend!=BT_HOOK_SI || e.kind!=BT_HOOK_BEFORE', '''        if(e.backend==BT_HOOK_TGS && e.kind==BT_HOOK_AFTER){
            if(pool.size()!=5)return false;
            for(int i=0;i<pool.size();++i){
                btSolverRowSample row;if(!pool.read(i,row))return false;
                if(btFabs(row.impulse)>1e-6)tgsLoaded=true;
            }
        }
''')
    s=insert(s,'            CHECK(watch.diag==.5','            CHECK(watch.tgsLoaded);\n')
    return s

Path(sys.argv[2]).write_text(limits(Path(sys.argv[1]).read_text()))
