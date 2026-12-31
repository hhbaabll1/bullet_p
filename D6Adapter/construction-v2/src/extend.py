"""Overlay the checked V1 and V2 sources exclusively in the build tree."""
from pathlib import Path
import sys,difflib,hashlib,shutil
a,w=map(lambda x:Path(x).resolve(),sys.argv[1:])
s=Path(__file__).resolve().parent
x=a/'external-v2'
assert not w.is_relative_to(a/'src') and not w.is_relative_to(x)
w.mkdir(exist_ok=False)
def sub(u,old,new,count=1):
    if u.count(old)!=count:raise RuntimeError(f'{old[:72]!r} matches {u.count(old)}')
    return u.replace(old,new)
delta=[]
def put(root,file,code):
    old=(root/file).read_text()
    name=('v1/' if root==a else 'v2/')+file
    (w/name).write_text(code)
    delta.extend(difflib.unified_diff(old.splitlines(True),code.splitlines(True),fromfile='a/'+name,tofile='b/'+name))
for base,path in ((a,'v1'),(x,'v2')):
    for part in ['include','src']:
        shutil.copytree(base/part,w/path/part)
p='include/d6adapter/joint.hpp'
u=(a/p).read_text()
key='    D6Status resetContinuity(const D6Quat* relativeSeed=nullptr);'
u=sub(u,key,key+'''
    // For the V2 object binding in this build.
    D6Status actorFrame(unsigned,D6Pose&) const noexcept;
    void enableSourceMode();
    bool sourceMode() const noexcept;
    D6Status sourcePair(D6Quat*) const noexcept;
    D6Status setSourcePair(const D6Quat*);''')
put(a,p,u)
p='src/state.hpp'
u='#include "orientation.h"\n'+(a/p).read_text()
u=sub(u,'    bool hasCover=false;', '''    bool sourceSetter=false,pairValid=false;
    D6Quat pair[2]={};
    D6Quat sourceOrientation(int i) const {
        const auto* b=ends[i].body;
        return b ? pack(b->getCenterOfMassTransform().getRotation()) : identityPose().q;
    }
    bool hasCover=false;''')
u=sub(u,'            if (diag.hasLastBatch && !retired) record(dt);','''            if (diag.hasLastBatch && !retired) {
                if (sourceSetter && config.desc.extended_limits) {
                    pair[0]=latest.body[0].q;pair[1]=latest.body[1].q;
                }
                record(dt);
            }''')
# Setter validation uses COM pose without consuming the previous signed sample.
u=sub(u,'        if (p.desc.extended_limits) {','''        if(sourceSetter) {
            const bool signedPose=committed && p.desc.extended_limits;
            if(signedPose && !pairValid)return D6_SOURCE_REJECTED;
            for(int k=0;k<2;++k){
                x.body[k].q=sourceOrientation(k);
                if(!d6b::body(x.body[k].q,signedPose?&pair[k]:nullptr))return D6_SOURCE_REJECTED;
            }
            q=btQuaternion::getIdentity();
            return D6_OK;
        }
        if (p.desc.extended_limits) {''')
u=sub(u,'        if (extended) { cover=q; hasCover=true; }','        if (extended && !sourceSetter) { cover=q; hasCover=true; }')
put(a,p,u)
p='src/joint.cpp'
u=(a/p).read_text()
key='        s.config=staged;\n        s.changed(reset,&candidate);'
u=sub(u,key,'''        if(s.sourceSetter){
            if(s.config.desc.extended_limits!=staged.desc.extended_limits)s.pairValid=false;
            s.wakeActors();
        }
'''+key)
u=sub(u,'    state_->changed(true);','    state_->changed(true);\n    state_->pairValid=false;')
key='D6Status Joint::resetContinuity('
u=sub(u,key,(s/'joint.inc').read_text()+'\n'+key)
put(a,p,u)
p='src/lifecycle.cpp'
u=(a/p).read_text()
u=sub(u,'    s.changed(true,&candidate);','    s.pairValid=false;\n    s.changed(true,&candidate);')
put(a,p,u)
p='src/core.cpp'
u='#include <d6b/host.h>\n'+(x/p).read_text()
u=sub(u,'        if(id==D6X_EXT_HOST)return hostTable(n,out);','''        if(id==D6B_EXT_HOST)return buildTable(n,out);
        if(id==D6X_EXT_HOST)return hostTable(n,out);''')
put(x,p,u)
p='src/internal.hpp'
u=(x/p).read_text()
put(x,p,sub(u,'bool hasWorlds();','bool hasWorlds();\nD6Status buildTable(uint32_t,void*);'))
p='src/host.cpp'
u='#include <d6b/host.h>\n#include "orientation.h"\n'+(x/p).read_text()
u=sub(u,'    D6Pose offsets[2]={};\n','')
u=sub(u,' offsets[k]=p.actor_in_com[k];','')
u=sub(u,'d.actor_in_com[k]=e.offsets[k];','\n                if(auto rc=e.joint.actorFrame(k,d.actor_in_com[k]))return rc;')
u=sub(u,'''            if(std::memcmp(e.bodies,d->bodies,sizeof(e.bodies)) ||
               std::memcmp(e.offsets,d->actor_in_com,sizeof(e.offsets))) return D6_INVALID;''','''            if(std::memcmp(e.bodies,d->bodies,sizeof(e.bodies)))return D6_INVALID;
            for(int k=0;k<2;++k) {
                D6Pose current;
                if(auto rc=e.joint.actorFrame(k,current))return rc;
                if(std::memcmp(&current,&d->actor_in_com[k],sizeof(current)))return D6_INVALID;
            }
            if(e.joint.sourceMode() && !d6b::setter(p.desc))return D6_INVALID;''')
u=sub(u,'D6Status create(H session,H wid,const D6XJointV2* desc,uint32_t bytes,H* out) {',
        'D6Status createImpl(H session,H wid,const D6XJointV2* desc,uint32_t bytes,H* out,bool source) {')
u=sub(u,'        entry.remember(*desc);','        if(source)entry.joint.enableSourceMode();\n        entry.remember(*desc);')
key='D6Status destroy(H w,H j) {'
u=sub(u,key,'''D6Status create(H session,H wid,const D6XJointV2* desc,uint32_t bytes,H* out) {
    return createImpl(session,wid,desc,bytes,out,false);
}
'''+(s/'host.inc').read_text()+'\n'+key)
key='D6Status hostTable(uint32_t bytes,void* out) {'
u=sub(u,key,'''D6Status buildTable(uint32_t n,void* out) {
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6BHostV2))return D6_BUFFER_SIZE;
    const D6BHostV2 table={D6X_ABI_V2,n,sizeof(D6BSampleV2),sizeof(D6BPairV2),
        sampleBuild,createSource,setPair,getPair,relativeSeed};
    std::memcpy(out,&table,sizeof table);return D6_OK;
}
'''+key)
put(x,p,u)
(w/'binding.patch').write_text(''.join(delta))
