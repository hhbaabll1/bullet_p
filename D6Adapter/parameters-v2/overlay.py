"""Assemble a separately versioned D6O client/worker from the pinned batch sources."""
from pathlib import Path
import subprocess as sp,sys,difflib,shutil
s=Path(__file__).resolve().parent
a=s.parent
w=Path(sys.argv[1])
if not __debug__ or w.resolve()!=w or not w.is_relative_to(a/'build') or w.exists():raise SystemExit(2)
for k in ('performance-v2','construction-v2','original-v2','external-v2'):
    sp.run(['sha256sum','--quiet','-c','SOURCE.sha256'],cwd=a/k,check=True)
sp.run([sys.executable,'-B',a/'performance-v2/ipc/overlay.py',a/'original-v2',w,str(w)+'.ipc.patch'],check=True)
diff=[]
def edit(name,*pairs):
    f=w/name
    old=t=f.read_text()
    for x,y in pairs:
        if t.count(x)!=1:raise ValueError((name,x,t.count(x)))
        t=t.replace(x,y)
    f.write_text(t)
    diff.extend(difflib.unified_diff(old.splitlines(True),t.splitlines(True),'before/'+name,'after/'+name))
(w/'include/d6u').mkdir()
for p in ('parameters.h','sdk.hpp'):shutil.copyfile(s/p,w/'include/d6u'/p)
edit('src/protocol.hpp',('GetWorld,Loads };','GetWorld,Loads,PreviewParameters,SetParameters };'))
edit('src/client.cpp',('#include <d6q/loads.h>','#include <d6q/loads.h>\n#include <d6u/parameters.h>'),
    ('D6Status extension(H h,',(s/'client.inc').read_text()+'\nD6Status extension(H h,'),
    ('id!=D6X_EXT_ORIGINAL &&','id!=D6U_EXT_PARAMETERS && id!=D6X_EXT_ORIGINAL &&'),
    ('if(size!=(id==D6Q_EXT_LOADS?', 'if(size!=(id==D6U_EXT_PARAMETERS?sizeof(D6UParametersV2):id==D6Q_EXT_LOADS?'),
    ('    if(id==D6Q_EXT_LOADS){','''    if(id==D6U_EXT_PARAMETERS){
        const D6UParametersV2 table{version,size,sizeof(D6DescV1),sizeof(D6UPreviewV2),
            previewParameters,setParameters};
        std::memcpy(out,&table,size);return D6_OK;
    }
    if(id==D6Q_EXT_LOADS){'''))
edit('src/joints.hpp',('#include <d6x/original.h>','''#include <d6x/original.h>
#include <d6u/parameters.h>
#include "PhysXRowToBullet.h"
#include "orientation.h"'''),
    ('    void update(const D6OJoint& j) {',(s/'joint.inc').read_text()+'''
    void update(const D6OJoint& j) {'''),
    ('''            auto& d=static_cast<Drive&>(raw());
            if(std::memcmp(&j.desc,&config.desc,sizeof(j.desc))!=0) d.setParameters(mapDrive(j.desc));
            if(j.options!=config.options || j.break_force!=config.break_force || j.break_torque!=config.break_torque)
                options(d,j);''',
     '''            auto& d=static_cast<Drive&>(raw());
            const bool descChanged=std::memcmp(&j.desc,&config.desc,sizeof j.desc)!=0;
            const bool optionsChanged=j.options!=config.options ||
                j.break_force!=config.break_force || j.break_torque!=config.break_torque;
            if(descChanged && optionsChanged && (j.options&D6O_CACHE)){
                // Cache enabling is the only option that can throw after validation
                // (exhausted epoch). Check the live descriptor and revision first.
                // On this serial worker none of the options can change a body pose
                // or the revision. The native setter still receives the RAW input.
                (void)previewParameters(j.desc);
                if(d.getParameterRevision()==UINT64_MAX)
                    throw std::overflow_error("D6Drive: parameter revision exhausted");
                options(d,j);
                setParameters(j.desc);
            } else {
                if(descChanged)setParameters(j.desc);
                if(optionsChanged)options(d,j);
            }'''))
edit('src/worker.cpp',('        case AddJoint:case Update:{','''        case PreviewParameters:
            r.put(joint(id).previewParameters(cmd.get<D6DescV1>()));break;
        case SetParameters:
            joint(id).setParameters(cmd.get<D6DescV1>());
            valid.at(id)=false;break;
        case AddJoint:case Update:{'''),
    ('                j.update(d);valid.at(d.id)=false;break;','''                // Re-submitting an unchanged configuration is not a new setter event.
                // Compare meaningful D6 fields only. Still run validate() for reserved fields.
                const bool unchanged=d.kind==D6O_D6 && d.options==c.options &&
                    d.break_force==c.break_force && d.break_torque==c.break_torque &&
                    !std::memcmp(&d.desc,&c.desc,sizeof d.desc);
                j.update(d);
                if(!unchanged)valid.at(d.id)=false;
                break;'''))
edit('src/map.cpp',('d.frame0=transform(input.frame[0]);\n    d.frame1=transform(input.frame[1]);',
    '''// Assign components without constructing a PxTransform from an unchecked quaternion.
    d.frame0.q=quat(input.frame[0].q);
    d.frame1.q=quat(input.frame[1].q);'''))
edit('CMakeLists.txt',('src/protocol.hpp)','src/protocol.hpp include/d6u/parameters.h)'),
    ('program(${name} src/worker.cpp src/map.cpp)','program(${name} src/worker.cpp src/map.cpp "${A}/construction-v2/src/orientation.cpp")'),
    ('PRIVATE "${A}/src")','PRIVATE "${A}/src" "${A}/construction-v2/src")'))
Path(str(w)+'.parameters.patch').write_text(''.join(diff))
