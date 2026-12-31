from pathlib import Path
import difflib,sys,shutil
source,target,patch=map(Path,sys.argv[1:])
shutil.copytree(source,target)
inc=target/'include/d6q'
inc.mkdir()
shutil.copyfile(Path(__file__).with_name('loads.h'),inc/'loads.h')
diff=[]
def edit(rel,*subs):
    f=target/'src'/rel
    old=s=f.read_text()
    for k,v in subs:
        if s.count(k)!=1:raise ValueError((rel,k,s.count(k)))
        s=s.replace(k,v)
    f.write_text(s)
    diff.extend(difflib.unified_diff(old.splitlines(True),s.splitlines(True),'a/src/'+rel,'b/src/'+rel))
edit('protocol.hpp',('GetJoint,GetWorld };','''GetJoint,GetWorld,Loads };
struct Progress {uint32_t done;D6Status status;};
constexpr uint32_t perPacket=sizeof(D6OJoint)/sizeof(D6OChange);
static_assert(perPacket>0,"load packet");'''))
edit('client.cpp',('#include "protocol.hpp"','#include "protocol.hpp"\n#include <d6q/loads.h>\n#include <algorithm>'),
     ('D6Status extension(H h,','''D6Status applyLoads(H h,const D6OChange* p,uint32_t stride,uint32_t count,uint32_t* done) noexcept {
    if(!done)return D6_INVALID;
    *done=0;
    if(!p && count)return D6_INVALID;
    if(stride!=sizeof(*p))return D6_BUFFER_SIZE;
    return withWorld(h,[&](Channel& c)->D6Status{
        Command packet{};packet.op=Loads;
        while(*done<count){
            packet.action=std::min(count-*done,perPacket);
            std::memcpy(packet.bytes,p+*done,packet.action*sizeof(*p));
            Progress r{};
            if(auto rc=c.call(packet,&r,sizeof r))return rc;
            if(r.done>packet.action || (r.status==D6_OK)!=(r.done==packet.action))return D6O_DISCONNECTED;
            *done+=r.done;
            if(r.status){msg(r.status,c.last,sizeof c.last);return r.status;}
        }
        return D6_OK;
    });
}
D6Status extension(H h,'''),
    ('if(id!=D6X_EXT_ORIGINAL)return','if(id!=D6X_EXT_ORIGINAL && id!=D6Q_EXT_LOADS)return'),
    ('if(size!=sizeof(D6XOriginalV2))','if(size!=(id==D6Q_EXT_LOADS?sizeof(D6QApiV2):sizeof(D6XOriginalV2)))'),
    ('const D6XOriginalV2 table{','''if(id==D6Q_EXT_LOADS){
        const D6QApiV2 batch{version,size,applyLoads};
        std::memcpy(out,&batch,size);return D6_OK;
    }
    const D6XOriginalV2 table{'''))
edit('worker.cpp',('case Change:{','''case Loads:{
            if(!cmd.action || cmd.action>perPacket)return D6_INVALID;
            Progress p{0,D6_OK};
            try{
                for(;p.done<cmd.action;++p.done){
                    D6OChange d;
                    std::memcpy(&d,cmd.bytes+p.done*sizeof d,sizeof d);
                    if(d.size!=sizeof d){p.status=D6_BUFFER_SIZE;break;}
                    if(d.version!=D6X_ABI_V2){p.status=D6_ABI_MISMATCH;break;}
                    if(d.action!=D6O_FORCE){p.status=D6_INVALID;break;}
                    auto it=bodies.find(d.id);
                    if(it==bodies.end()){p.status=D6O_NO_BODY;break;}
                    it->second->apply(d);
                }
            }catch(D6Status rc){p.status=rc;}
            catch(const std::invalid_argument&){p.status=D6_INVALID;}
            catch(const std::exception&){p.status=D6_SOURCE_REJECTED;}
            catch(...){p.status=D6_INTERNAL;}
            r.put(p);break;
        }
        case Change:{'''))
patch.write_text(''.join(diff))
