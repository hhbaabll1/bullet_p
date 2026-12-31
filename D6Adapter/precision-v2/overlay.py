"""Build a checked overlay in a fresh binary tree, never in either source tree."""
from pathlib import Path
import sys, re, difflib, shutil

w, a = [Path(x).resolve() for x in sys.argv[1:]]
s = Path(__file__).resolve().parent
o = w/'mapping/base/overlay'
g = w/'precision'
g.mkdir()
inc = g/'include/d6n'
inc.mkdir(parents=True)
shutil.copy(s/'numeric.hpp', g)
diff = []
def edit(p, changes, dest=None):
    old = v = p.read_text()
    for pattern, new in changes:
        if v.count(pattern)!=1:
            raise ValueError((p, pattern, v.count(pattern)))
        v = v.replace(pattern,new)
    if p.name in ('detail.hpp','project.cpp','btSolverHooks.cpp'):v='#include "numeric.hpp"\n'+v
    path=dest or p
    name=str(path.relative_to(w))
    if not path.resolve().is_relative_to(w):raise ValueError(path)
    diff.extend(difflib.unified_diff(old.splitlines(True),v.splitlines(True),'a/'+name,'b/'+name))
    path.write_text(v)

# Generate the public binary64 carriers AND the memberwise conversions from the
# frozen C declarations. Never alias packed floats as doubles or copy padding.
prep=(a/'include/d6adapter/prep.h').read_text()
host=(a/'external-v2/include/d6x/host.h').read_text()
defs=prep[prep.index('typedef struct'):prep.index('} D6BatchV1;')+len('} D6BatchV1;')]
defs=re.sub(r'typedef struct \{[^{}]*\} D6InputV1;', '', defs)
defs+='\n'+host[host.index('typedef struct'):host.index('} D6XJointV2;')+len('} D6XJointV2;')]
decl=dict((n,b) for b,n in re.findall(r'typedef struct\s*\{(.*?)\}\s*(\w+);',re.sub(r'/\*.*?\*/','',defs,flags=re.S),re.S))
wide=re.sub(r'\bfloat\b','double',defs)
for name in decl:
    name2='D6N'+name[2:].replace('V1','V2').replace('XJoint','Joint')
    wide=re.sub(r'\b'+name+r'\b',name2,wide)
(inc/'host.h').write_text((s/'host.h.in').read_text().replace('@types@',wide))
paths=[]
def emit(t,path,depth):
    pad='    '*depth
    if t=='float':
        paths.append(path)
        guard=''
        if path.endswith(('.mod0','.mod1')):
            guard='(a'+path.rsplit('.',1)[0]+'.flags & (D6_SPRING|D6_RESTITUTION)) && '
        return pad+'if('+guard+'!d6n::input(a'+path+',b'+path+',exact))return false;\n'
    if t in ('int32_t','uint32_t','uint64_t','D6XHandle'):
        if path in ('.version','.size'):return ''
        return pad+'b'+path+'=a'+path+';\n'
    text=''
    for f in decl[t].split(';'):
        if not f.strip():continue
        ty,names=f.split(None,1)
        for v in names.split(','):
            key,n=re.fullmatch(r'(\w+)(?:\[(\w+)\])?',v.strip()).groups()
            field=path+'.'+key
            if not n:text+=emit(ty,field,depth);continue
            i='i'+str(depth)
            end='a.count' if n=='D6PREP_MAX_ROWS' else n
            text+=pad+'for(unsigned '+i+'=0;'+i+'<'+end+';++'+i+'){\n'
            text+=emit(ty,field+'['+i+']',depth+1)+pad+'}\n'
    return text
with (g/'members.inc').open('w') as dst:
    for kind,name in [('Joint','D6XJointV2'),('Batch','D6BatchV1')]:
        paths.clear()
        dst.write('template<class A,class B> bool copy'+kind+'(const A& a,B& b,bool exact){\n')
        dst.write('    b.version=D6X_ABI_V2;b.size=sizeof(b);\n')
        dst.write(emit(name,'',1)+'    return true;\n}\n')
        (g/(kind+'.fields')).write_text('\n'.join(paths)+'\n')
shutil.copy(s/'binding.inc',g)
v1,v2=o/'v1/src',o/'v2/src'
shutil.copy(s/'numeric.hpp',v1)
# Both legacy users and the versioned extension use these boundaries.
common='#include "numeric.hpp"'
extra=common+'\n#include <d6n/host.h>'
edit(v2/'internal.hpp',[('D6Status hostTable(', 'D6Status numericTable(uint32_t,void*);\nD6Status hostTable(')])
edit(v2/'core.cpp',[
 ('#include <atomic>',extra+'\n#include <atomic>'),
 ('if(id==D6B_EXT_HOST)','if(id==D6N_EXT_HOST)return numericTable(n,out);\n        if(id==D6B_EXT_HOST)'),
 ('''for(uint32_t i=0;i<count;++i) {
        const double d=src[i];
        if(!std::isfinite(d)||std::abs(d)>std::numeric_limits<float>::max()||(d!=0&&float(d)==0))return D6X_RANGE;
    }
    for(uint32_t i=0;i<count;++i)out[i]=float(src[i]);''',
 '''if(!d6n::environment())return D6_UNSUPPORTED;
    // Atomic validation without allocating an unbounded temporary.
    for(uint32_t i=0;i<count;++i) {
        if(!d6n::fitsSource(src[i]))return D6X_RANGE;
    }
    for(uint32_t i=0;i<count;++i)out[i]=static_cast<float>(src[i]); // preflighted''')])
edit(v1/'detail.hpp',[
 ('''return std::abs(x)>std::numeric_limits<float>::max()
        ? std::numeric_limits<float>::quiet_NaN() : static_cast<float>(x);''','return d6n::source(x);'),
 ])
edit(v1/'world.cpp',[
 ('x>=btScalar(std::numeric_limits<float>::max()) ? std::numeric_limits<float>::max() : float(x)','d6n::breakLimit(x)'),
 ('totals,float(s.duration)','totals,detail::narrow(s.duration)'),
 ('const int steps=btPhysXTgsDynamicsWorld::stepSimulation(dt,maxSteps,fixedDt);',
 '''// Use the original rejection path to clear prior batches, status and caches.
    btScalar hostTime;float sourceTime;
    const bool validTime=handles_.empty() || (std::isfinite(dt) && dt>=0 &&
        (dt==0 || d6n::step(maxSteps>0?fixedDt:dt,hostTime,sourceTime)));
    const int steps=validTime?btPhysXTgsDynamicsWorld::stepSimulation(dt,maxSteps,fixedDt):-1;''')])
edit(v2/'host.cpp',[
 ('#include <d6a/host.hpp>',extra+'\n#include <d6a/host.hpp>'),
 ('''bool fits(double value) {
    return std::isfinite(value) && value>=0 && value<=std::numeric_limits<btScalar>::max() &&
           (!value || btScalar(value)!=0);
}
D6Status thresholds(H w,H j,double f,double t) {
    if(!fits(f) || !fits(t)) return D6X_RANGE;
    return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.setBreakForce(btScalar(f),btScalar(t));});''',
 '''D6Status thresholds(H w,H j,double f,double t) {
    btScalar force,torque;
    if(!d6n::environment())return D6_UNSUPPORTED;
    if(f<0 || t<0 || !d6n::input(f,force) || !d6n::input(t,torque))return D6X_RANGE;
    return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.setBreakForce(force,torque);});'''),
 ('''if(!fits(request.dt) || !request.dt || !request.substeps || request.substeps>D6X_MAX_SUBSTEPS) return D6X_RANGE;
    const btScalar dt=btScalar(request.dt);
    // A double host still needs a positive representable float time for PhysX.
    if(request.dt>std::numeric_limits<float>::max() || !std::isnormal(float(dt))) return D6X_RANGE;''',
 '''btScalar dt; float sourceTime;
    if(!request.substeps || request.substeps>D6X_MAX_SUBSTEPS ||
       !d6n::step(request.dt,dt,sourceTime))return D6X_RANGE;'''),
 ('!std::isfinite(1.f/float(dt)) || !world.getConstraintSolver()', '!world.getConstraintSolver()'),
 ('if(!(dt>0) || !std::isfinite(dt) || !n)return D6_INVALID;', '''btScalar nativeTime;float sourceTime;
        if(!n || !d6n::step(dt,nativeTime,sourceTime))return D6_INVALID;'''),
 ('D6Status frame(H w,H j,','#include "binding.inc"\nD6Status frame(H w,H j,'),
 ('D6Status hostTable(uint32_t bytes,void* out) {','''D6Status numericTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6NHostV2))return D6_BUFFER_SIZE;
    const D6NHostV2 t{D6N_ABI_V2,n,sizeof(btScalar),sizeof(D6NJointV2),sizeof(D6NBatchV2),
        sizeof(D6NStateV2),numericContract,numericProject,numericEncode,numericDecode,numericWiden,numericInspect};
    std::memcpy(out,&t,n);return D6_OK;
}
D6Status hostTable(uint32_t bytes,void* out) {''')])
edit(a/'preprocessing-v2/src/project.cpp',[
 ('''if (!std::isfinite(v) || std::abs(v)>std::numeric_limits<float>::max())
                return D6_INVALID;
            const float value=float(v);
            if (v!=0 && value==0) return D6_INVALID;''',
 '''float value;
            if (!d6n::environment() || !d6n::input(v,value))return D6_INVALID;'''),
 ],g/'project.cpp')
hooks=w/'overlay/src/BulletDynamics/ConstraintSolver/btSolverHooks.cpp'
edit(hooks,[
 ('bool admissible(btScalar n,const btSolverRowSample& r,bool fp32){', 'bool admissible(btScalar& n,const btSolverRowSample& r,bool fp32){'),
 ('''return std::isfinite(n) && n>=r.lower && n<=r.upper &&
        (!fp32 || (std::isfinite(float(n)) && (n==0 || float(n)!=0)));''',
 '''if(!std::isfinite(n) || !(n>=r.lower && n<=r.upper))return false;
    if(!fp32)return true;
    float seed;
    if(!d6n::input(n,seed) || seed<r.lower || seed>r.upper)return false;
    n=seed;
    return true;'''),
 ('return event.nativeFloat?btScalar(float(next)):next;','return next;'),
 ('p->seed=b->event.nativeFloat?btScalar(float(value)):value;','p->seed=value;'),
 ])
(w/'precision.patch').write_text(''.join(diff))
