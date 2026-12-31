"""Build the isolated historical client/worker from the pinned original-v2.
No edits in the old project or its installed files."""
from pathlib import Path
import difflib,sys
old,out=map(Path,sys.argv[1:])
patch=[]
def change(name,edits):
    before=(old/'src'/name).read_text()
    data=before
    for k,v in edits:
        if data.count(k)!=1: raise RuntimeError((name,k,data.count(k)))
        data=data.replace(k,v)
    (out/name).write_text(data)
    patch.extend(difflib.unified_diff(before.splitlines(True),data.splitlines(True),'original-v2/src/'+name,'history/'+name))
change('protocol.hpp',[
    ('#include <d6x/original.h>','#include <d6h/history.h>'),
    ('GetJoint,GetWorld','GetJoint,GetWorld,Trace,Cell'),
    ('    Op op;',"""    Op op;
    D6HOptions options{D6H_ABI_V2,sizeof(D6HOptions),D6H_PGS,D6H_FAST,0,0,0,0,0,0,0,0,0,0};
    uint32_t phase=0,space=0,row=0,col=0;""")])
change('client.cpp',[
    ('d6-original-fp32','d6-history-fp32'),
    ('D6Status d6x_query(','D6Status d6h_query('),
    ('    if(code!=D6O_DISCONNECTED',"""    if(code==D6H_FALLBACK || code==D6H_NO_CALL){
        const char* why=code==D6H_FALLBACK?"historical matrix solve failed or fell back":"no captured matrix or step";
        if(!out)return D6_INVALID;
        if(bytes<=std::strlen(why))return D6_BUFFER_SIZE;
        std::strcpy(out,why);return D6_OK;
    }
    if(code!=D6O_DISCONNECTED"""),
    ('D6Status create(H session,const D6OWorld* d,uint32_t n,H* out) noexcept{',"""D6Status historyCreate(H session,const D6OWorld* d,uint32_t n,const D6HOptions* opt,uint32_t z,H* out) noexcept{
    if(auto rc=check(opt,z))return rc;
    if(opt->backend>D6H_NEWTON || opt->assembly>1 || opt->reduce>1 || opt->capture>1 ||
       (!opt->backend && opt->assembly))return D6_INVALID;"""),
    ('cmd.op=Open;', 'cmd.op=Open;cmd.options=*opt;'),
    ('D6Status destroy(H h)',"""D6Status create(H session,const D6OWorld* d,uint32_t n,H* out){
    const D6HOptions opt{D6H_ABI_V2,sizeof opt,D6H_PGS,D6H_FAST,0,0,0,0,0,0,0,0,0,0};
    return historyCreate(session,d,n,&opt,sizeof opt,out);
}
D6Status destroy(H h)"""),
    ('D6Status extension(H h,',"""D6Status historyTrace(H h,D6HTrace* trace,uint32_t bytes){return get<Trace>(h,0,trace,bytes);}
D6Status historyCell(H h,uint32_t phase,uint32_t space,uint32_t i,uint32_t j,D6HCell* out,uint32_t bytes){
    if(!out || phase>1 || space>1)return D6_INVALID;
    if(bytes!=sizeof *out)return D6_BUFFER_SIZE;
    Command cmd{};cmd.op=Cell;cmd.phase=phase;cmd.space=space;cmd.row=i;cmd.col=j;
    return withWorld(h,[&](Channel& c){return c.call(cmd,out,bytes);});
}
D6Status extension(H h,"""),
    ('if(id!=D6X_EXT_ORIGINAL)', 'if(id!=D6X_EXT_ORIGINAL && id!=D6H_EXT_HISTORY)'),
    ('if(size!=sizeof(D6XOriginalV2))','if(size!=(id==D6H_EXT_HISTORY?sizeof(D6HApiV2):sizeof(D6XOriginalV2)))'),
    ('    const D6XOriginalV2 table',"""    if(id==D6H_EXT_HISTORY){
        const D6HApiV2 api{version,size,sizeof(D6HOptions),sizeof(D6HTrace),sizeof(D6HCell),
                          historyCreate,historyTrace,historyCell};
        std::memcpy(out,&api,size);return D6_OK;
    }
    const D6XOriginalV2 table""")])
change('worker.cpp',[
    ('#include "joints.hpp"','#include "joints.hpp"\n#include "history.hpp"'),
    ('    physxbridge::TwoPhasePGS solver{ctx};','    historical::Engine engine;'),
    ('world{ctx,&dispatch,&broad,&solver,&config}', 'world{ctx,&dispatch,&broad,engine.solver.get(),&config}'),
    ('    Scene(){','    explicit Scene(D6HOptions options):engine(ctx,options){'),
    ('    Scene scene;', '    std::unique_ptr<Scene> scene;'),
    ('try { r.rc=scene.run(c,r); }',"""try {
            if(!scene){
                if(c.op!=wire::Open)return 2;
                scene=std::make_unique<Scene>(c.options);
            }
            r.rc=scene->run(c,r);
        }"""),
    ('    void configure(const D6OWorld& d){',"""    void configure(const D6OWorld& d){
        if(engine.matrix && d.flags)throw std::invalid_argument("PGS options are unavailable on the historical MLCP world");"""),
    ('        s.requested=world.stepSimulation(d.dt,d.max_substeps,d.fixed_dt);',"""        engine.begin();
        try {s.requested=world.stepSimulation(d.dt,d.max_substeps,d.fixed_dt);}
        catch(...){engine.finish(ctx.positionPhases-p,ctx.velocityPhases-v);throw;}
        if(auto rc=engine.finish(ctx.positionPhases-p,ctx.velocityPhases-v))throw rc;"""),
    ('        case GetWorld:',"""        case Trace:
            if(!engine.observer.trace.submitted)return D6H_NO_CALL;
            r.put(engine.observer.trace);break;
        case Cell:return engine.observer.read(cmd,r);
        case GetWorld:""")])
(out/'history.patch').write_text(''.join(patch))
