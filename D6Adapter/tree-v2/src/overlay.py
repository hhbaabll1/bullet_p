"""Extend the pinned Step 16 build copies. Keep original repositories read-only."""
from pathlib import Path
import difflib,sys,shutil
w=Path(sys.argv[1]).resolve()
root=w/'overlay/src/BulletDynamics'
inc=root/'ConstraintSolver'
o=w/'mapping/base/overlay'
src=Path(__file__).parent
assert (w/'life.patch').is_file() and not (w/'tree.patch').exists()
diff=[]
def sub(s,k,v,n=1):
    if s.count(k)!=n:raise ValueError('anchor: '+k+' count='+str(s.count(k)))
    return s.replace(k,v)
def edit(f,fn):
    old=f.read_text()
    new=fn(old)
    if old==new:raise ValueError(str(f))
    name=f.relative_to(w).as_posix()
    diff.extend(difflib.unified_diff(old.splitlines(True),new.splitlines(True),'a/'+name,'b/'+name))
    f.write_text(new)
def insert(s,k,text):return sub(s,k,text+k)
def between(s,a,b):
    i=s.index(a)
    return s[i:s.index(b,i)]
def part(name):return (src/(name+'.inc')).read_text()


v1=o/'v1/src'
edit(v1/'provider.hpp',lambda s:insert(s,'    static D6PApiV2 projection', '    static void raw(Session& s){s.advanced_=false;}\n'))
edit(v1/'state.hpp',lambda s:insert(s,'    World* manager=nullptr;','    bool trackedTree=false;\n').replace('masked=owner()->isEnabled() && sleeping();','masked=owner()->isEnabled() && !(trackedTree && linked()) && sleeping();'))
edit(v1/'lifecycle.cpp',lambda s:sub(sub(s,'if (!s.manager && n)','if (!s.manager && !s.trackedTree && n)'),
    'if (!state_->manager) return D6_UNSUPPORTED;', 'if (!state_->manager && !state_->trackedTree) return D6_UNSUPPORTED;'))
def actors(s):
    for k in ('capture','matches','apply','supported'):
        s=sub(s,'    bool '+k+'(World& world,','    template<class W> bool '+k+'(W& world,')
    return s
edit(v1/'actor_state.hpp',actors)
edit(o/'v2/src/host.cpp',lambda s:'#include <d6a/host.hpp>\n#include "tree_image.hpp"\n'+insert(s,'D6Status World::bind(H& out)',part('tree')))
# No public host data layout or vtable change. Use the existing lifecycle
# friendship only inside the pinned isolated Featherstone translation unit.
up=Path(sys.argv[2])
for rel in ['Dynamics/btPhysXConstraintLifecycle.h','Featherstone/btPhysXArticulationDynamicsWorld.cpp']:
    dst=root/rel
    dst.parent.mkdir(parents=True,exist_ok=True)
    shutil.copyfile(up/rel,dst)
    if rel.endswith('.h'):
        def add(s):
            s=sub(s,'#include "btPhysXRuntimeState.h"','#include "BulletDynamics/Dynamics/btPhysXRuntimeState.h"')
            i=s.index('public:',s.index('class btPhysXConstraintLifecycle\n{'))+7
            return s[:i]+'\n    struct TreeImage;\n'+s[i:]
        edit(dst,add)
        dest=w/'runtime/include/BulletDynamics'/rel
        dest.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(dst,dest)
    else:
        edit(dst,lambda s:s+'\n'+part('image'))
def example(s):
    s=insert(s,'int main(int argc,char** argv)',part('example'))
    return '#include <d6a/host.hpp>\n'+insert(s,'    OK(api.extension(session,D6X_EXT_HOST,','    treeExample(session);\n')
edit(o/'prepared.cpp',example)
(w/'tree.patch').write_text(''.join(diff))
