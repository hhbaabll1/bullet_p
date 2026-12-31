"""Amend the Step 5 binary tree only. All anchors must be unique."""
from pathlib import Path
import difflib,sys,shutil
w=Path(sys.argv[1]).resolve()
src=Path(__file__).resolve().parent
g=w/'precision'
(g/'include/d6j').mkdir()
shutil.copy(src/'host.h',g/'include/d6j')
for f in ['ordered.hpp','strict.inc','dispatch.inc']:shutil.copy(src/f,g)
base=w/'mapping/base/overlay'
diff=[]
def edit(name,pairs):
    p=base/name
    assert p.resolve().is_relative_to(w)
    old=x=p.read_text()
    for a,b in pairs:
        if x.count(a)!=1:raise ValueError((p,a,x.count(a)))
        x=x.replace(a,b)
    diff.extend(difflib.unified_diff(old.splitlines(True),x.splitlines(True),'a/'+name,'b/'+name))
    p.write_text(x)
edit('v1/src/state.hpp',[
    ('#include <d6t/host.h>','#include <d6t/host.h>\n#include <d6j/host.h>'),
    ('    bool response64=false;', '''    unsigned jPolicy=0,jCalls=0;
    std::vector<D6JSampleV2> jTrace;
    bool response64=false;'''),
    ('        rowSample=false;', '        jCalls=0;\n        rowSample=false;')])
edit('v1/src/world.cpp',[
    ('#include "effective.hpp"','#include "effective.hpp"\n#include "ordered.hpp"'),
    ('    static btScalar updateRow(', '#include "strict.inc"\n    static btScalar updateRow('),
    ('            p.residual=d6r::apply(si,a,b,row,int(p.mode),p.scale[0],p.scale[1]);',
     '''            if(state.jPolicy){
                if(!strictRow(state,p,a,b,row))return reject();
            }else p.residual=d6r::apply(si,a,b,row,int(p.mode),p.scale[0],p.scale[1]);''')])
edit('v2/src/internal.hpp',[('D6Status effectiveTable(', 'D6Status jTable(uint32_t,void*);\nD6Status effectiveTable(')])
edit('v2/src/core.cpp',[
    ('#include <d6e/host.h>','#include <d6e/host.h>\n#include <d6j/host.h>'),
    ('if(id==D6E_EXT_HOST)', 'if(id==D6J_EXT_HOST)return jTable(n,out);\n        if(id==D6E_EXT_HOST)')])
edit('v2/src/host.cpp',[
    ('#include "effective.hpp"','#include "effective.hpp"\n#include "ordered.hpp"'),
    ('bool response64=false) {','bool response64=false,unsigned rowPolicy=0) {'),
    ('Access::state(entry.joint).response64=response64;', '''Access::state(entry.joint).response64=response64;
        Access::state(entry.joint).jPolicy=rowPolicy;'''),
    ('#include "effective.inc"','#include "effective.inc"\n#include "dispatch.inc"'),
    ('    uint32_t signature() const {','''    unsigned jPolicy=0;
    uint32_t signature() const {
        // 0x91..0x93 are outside legacy and D6E signatures. No layout change.
        if(jPolicy)return UINT32_C(0x90000000)|(jPolicy<<24)|(uint32_t(sweeps)+1u);'''),
    ('m.response64=s.response64;', 'm.response64=s.response64;m.jPolicy=s.jPolicy;'),
    ('D6Status effectiveTable(uint32_t n,void* out){','''D6Status jTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6JHostV2))return D6_BUFFER_SIZE;
    const D6JHostV2 v{D6J_ABI_V2,n,sizeof(btScalar),sizeof(D6JInputV2),sizeof(D6JResultV2),
      sizeof(D6JSampleV2),sizeof(D6JInfoV2),D6J_MAX_TRACE,jCreate,jInfo,jEvaluate,jCapture,jRead};
    std::memcpy(out,&v,n);return D6_OK;
}
D6Status effectiveTable(uint32_t n,void* out){''')])
(w/'ordered.patch').write_text(''.join(diff))
