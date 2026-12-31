"""Build the adapter-only D6Z constraint-axis precision extension, on the 21.5 SDK."""
from pathlib import Path
import os,sys,shlex,subprocess as sp,difflib,json,hashlib,shutil,concurrent.futures
if not __debug__:raise RuntimeError('enable assertions')
A,S,L,J,T,C,W,R=[Path(os.environ[k]) for k in ('A','S','L','J','T','C','W','R')]
kind=sys.argv[1]
assert kind in ('release','san')
base=J/kind/'install'
obj=W/kind
report=R/('build-'+kind)
override=obj/'override'
I=obj/'install'
for d in [obj,report,override]:d.mkdir(parents=True,exist_ok=True)
if not I.exists():shutil.copytree(base,I,symlinks=True)
assert I.resolve()==I and I.is_relative_to(W) and W.resolve()==W
if not (W/'deps').exists():(W/'deps').symlink_to(J/'deps')
diff=[]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def check(p,h):
    assert sha(p)==h,(p,sha(p))
    return p.read_text()
def one(s,a,b):
    assert s.count(a)==1,(a,s.count(a))
    return s.replace(a,b)
def save(p,d,x):
    d.parent.mkdir(parents=True,exist_ok=True)
    d.write_text(x)
    diff.extend(difflib.unified_diff(p.read_text().splitlines(True),x.splitlines(True),'before/'+p.name,'after/'+p.name))
zh=Path('d6z/host.h')
xh=Path('d6x/host.hpp')
z=check(base/'include'/zh,'9d52e1890f61e6ed44fb1afd1959d50662deed0858c2f9b39aefca3ec76fd52f')
z=one(z,'D6Z_GRID32=2 };','''D6Z_GRID32=2, D6Z_RHS32=3 };
/* RHS32 is an explicit double-host step for D6J_SOURCE32 PGS rows.
   Free motion retains host width. Round constrained axial spin and translation
   components of axis-aligned prepared linear rows on D6-exclusive bodies.
   Native SI neighbours keep host integration. No contacts or interleaving.
   In this mode position_bytes is 8. The low 3 bits in reserved are the
   applied XYZ prediction mask on A, bits 3..5 on B. Bits 6 and 7
   denote axial constraint rotation prediction on A and B respectively. */''')
x=check(base/'include'/xh,'77df0fe4b3ec0e0927c92fec612d1a2738baec125c2856f93359e06a2db93061')
x=one(x,'    D6XHandle handle_=0;','''    D6XHandle handle_=0;
#if D6_HOST_BYTES == 8
    void integrateTransforms(btScalar) override;
#endif''')
for n,v in [(zh,z),(xh,x)]:
    save(base/'include'/n,override/n,v)
    shutil.copyfile(override/n,I/'include'/n)
for part in ['v1/src','v2/src']:
    d=obj/part
    if not d.exists():shutil.copytree(C/part,d)
host=C/'v2/src/host.cpp'
world=C/'v1/src/world.cpp'
h=check(L/'release/host.cpp','048e9024fed6e6861ef554dfa1ec41623528e558ff9ace840202c9d633a14aa1')
h=one(h,'namespace d6x {','#include "rhs.hpp"\nnamespace d6x {')
h=one(h,'btTwo::Session plan;', 'd6rhs::Plan plan;')
h=one(h,'plan.ordinal=0;plan.stage.clear();','plan.axes.clear();plan.ordinal=0;plan.stage.clear();')
h=one(h,'if(mode!=D6Z_GRID32 && mode!=D6Z_RELATIVE64)','if(mode!=D6Z_RHS32 && mode!=D6Z_GRID32 && mode!=D6Z_RELATIVE64)')
h=one(h,'if(spatial && s.jPolicy!=D6J_MIXED64 && s.jPolicy!=D6J_HOST64)return D6_UNSUPPORTED;', '''if(spatial==D6Z_RHS32){
                        if(s.jPolicy!=D6J_SOURCE32)return D6_UNSUPPORTED;
                    } else if(spatial && s.jPolicy!=D6J_MIXED64 && s.jPolicy!=D6J_HOST64)return D6_UNSUPPORTED;''')
h=one(h,'if(sizeof(btScalar)!=8 || (mode==D6Z_GRID32 &&','''if(mode==D6Z_RHS32 && (opt->flags&(D6T_INTERLEAVED|D6T_CONTACTS)))return D6_UNSUPPORTED;
    if(sizeof(btScalar)!=8 || (mode==D6Z_GRID32 &&''')
h=one(h,'void World::removeConstraint(', (S/'integrate.inc').read_text()+'\nvoid World::removeConstraint(')
save(L/'release/host.cpp',obj/'v2/src'/host.name,h)
v=check(world,'56caaacc6c9d7793fcea1b76315cc34dfeb249df5cd4e8e4eb2dbbe57b6a1976')
v=one(v,'#include "state.hpp"','#include "state.hpp"\n#include "rhs.hpp"')
v=one(v,'pair->interleaved || pair->contacts?sizeof(btScalar):s.phasePrecision->feedback_bytes','pair->interleaved || pair->contacts || pair->spatial==D6Z_RHS32?sizeof(btScalar):s.phasePrecision->feedback_bytes')
v=one(v,'        prepared.resize(plan.active.count);','''        prepared.resize(plan.active.count);
        if(pair && pair->spatial==D6Z_RHS32 && plan.active.count){
            auto& masks=d6rhs::plan(*pair).axes;
            for(unsigned k=0;k<2;++k){
                auto* b=s.ends[k].body;
                if(!b || b->isStaticOrKinematicObject())continue;
                auto& axes=masks[b];
                for(unsigned i=0;i<plan.active.count;++i){
                    const auto& r=plan.active.rows[i];
                    axes.add(vec(k?r.linear1:r.linear0));
                    if(r.flags&D6_ANGULAR)axes.addSpin(vec(k?r.angular1:r.angular0));
                }
            }
        }''')
v=one(v,'        auto& t=*s.phase;\n        if(commit){','''        auto& t=*s.phase;
        if(!commit && call.spatial==D6Z_RHS32 && !call.native){
            // SI has already applied its final increments. Round the position
            // snapshot and final spin independently before the host swaps them.
            // A free rotational component excludes the full vector. This is
            // idempotent when several joints share an endpoint.
            auto& p=d6rhs::plan(call);
            for(auto& end:s.ends){
                auto* b=end.body;
                auto i=p.axes.find(b);
                auto m=p.motion.find(b);
                if(i==p.axes.end() || m==p.motion.end())continue;
                auto spin=b->getAngularVelocity();
                auto& motion=m->second.angular;
                if(!i->second.axial(motion) || !i->second.axial(spin))continue;
                for(int axis=0;axis<3;++axis){
                    spin[axis]=float(spin[axis]);
                    motion[axis]=float(motion[axis]);
                    if(!std::isfinite(spin[axis]) || !std::isfinite(motion[axis]))
                        throw std::domain_error("invalid angular snapshot");
                }
                b->setAngularVelocity(spin);
            }
        }
        if(commit){
            if(call.spatial==D6Z_RHS32 && s.spatial){
                auto& p=d6rhs::plan(call);
                s.spatial->position_bytes=8;
                s.spatial->reserved=0;
                for(int k=0;k<2;++k)if(p.motion.count(s.ends[k].body))
                    {
                        auto it=p.axes.find(s.ends[k].body);
                        s.spatial->reserved|=p.mask(s.ends[k].body)<<(3*k);
                        if(it!=p.axes.end() && it->second.rotated)s.spatial->reserved|=1u<<(6+k);
                    }
            }''')
save(world,obj/'v1/src'/world.name,v)
state=C/'v1/src/state.hpp'
a=check(state,'0ea49c3b68cfe963227a8d0f5bee1472a8c6b194137166dbaba884e0e805cd8e')
a=one(a,'namespace d6 {','extern "C" void d6rhsGetRotation(const double*,float*);\nnamespace d6 {')
a=one(a,'        return b ? pack(b->getCenterOfMassTransform().getRotation()) : identityPose().q;', '''        if(b){
            auto* call=btTwo::get(world);
            if(call && call->spatial==D6Z_RHS32 && jPolicy==D6J_SOURCE32){
                // Read the original FP32 transform rotation before the common
                // source setter performs unit validation and sign continuity.
                double m[12];float r[4];
                btTwo::copyPose(m,b->getCenterOfMassTransform());
                d6rhsGetRotation(m+3,r);
                return {r[0],r[1],r[2],r[3]};
            }
        }
        return b ? pack(b->getCenterOfMassTransform().getRotation()) : identityPose().q;''')
save(state,obj/'v1/src/state.hpp',a)
(report/'adapter.patch').write_text(''.join(diff))
commands=json.loads((T/'compile_commands.json').read_text())
def compile1(ref):
    cmd,=[shlex.split(a['command']) for a in commands if a['file']==str(ref) and '-DBT_USE_DOUBLE_PRECISION' in a['command']]
    cmd=[cmd[0],'-I'+str(override),'-I'+str(S),*cmd[1:cmd.index('-o')]]
    cmd+=['-I'+str(p) for p in [A/'recovery-boundary-v2',A/'special-contact-v2',I/'include',ref.parent]]
    if kind=='san':cmd+=['-O1','-g1','-fsanitize=address,undefined','-fno-sanitize-recover=all','-fno-omit-frame-pointer']
    dst=obj/(ref.name+'.o')
    cmd+=['-std=c++17','-fmax-errors=5','-o',str(dst),'-c',str(obj/ref.relative_to(C))]
    (report/(ref.name+'.cmd')).write_text(shlex.join(cmd)+'\n')
    sp.run(cmd,check=True)
    return dst
refs=[host,world]+[C/'v1/src'/n for n in ('advanced.cpp','checkpoint.cpp','joint.cpp','lifecycle.cpp')]
with concurrent.futures.ThreadPoolExecutor(3) as pool:objs=list(pool.map(compile1,refs))
rot=obj/'rotation.cpp.o'
flags=['-O3'] if kind=='release' else ['-O1','-g1','-fsanitize=address,undefined','-fno-sanitize-recover=all','-fno-omit-frame-pointer']
sp.run(['c++','-std=c++17','-ffp-contract=off','-DNDEBUG','-fno-gnu-unique',*flags,'-I'+str(A.parent/'D6/bullet/bullet3-master/src'),'-c',S/'rotation.cpp','-o',rot],check=True)
objs.append(rot)
lib=I/'lib/libD6BuildHost_double.a'
old=base/lib.relative_to(I)
tmp=obj/'candidate.a'
shutil.copyfile(old,tmp)
sp.run(['ar','rcs',tmp,*objs],check=True)
def members(p):return sp.check_output(['ar','t',p],text=True).splitlines()
assert members(tmp)==members(old)+['rotation.cpp.o']
changes=[]
for k in members(old):
    if sp.check_output(['ar','p',old,k])!=sp.check_output(['ar','p',tmp,k]):changes.append(k)
assert {'host.cpp.o','world.cpp.o'}.issubset(changes)
changes.append('rotation.cpp.o')
tmp.replace(lib)
modified=[p.relative_to(I).as_posix() for p in I.rglob('*') if p.is_file() and sha(p)!=sha(base/p.relative_to(I))]
assert sorted(modified)==['include/d6x/host.hpp','include/d6z/host.h','lib/libD6BuildHost_double.a'],modified
(report/'changes.json').write_text(json.dumps(dict(objects=changes,files=modified,original=sha(old),candidate=sha(lib)),indent=2))
print('Built',kind,modified,flush=True)
