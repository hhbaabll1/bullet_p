# Additional hooks on the pinned D6H veneer. No implementation crosses into the host.
def more(name,pairs):
    p=out/name
    t=oldText=p.read_text()
    for x,y in pairs:
        if t.count(x)!=1: raise RuntimeError((name,x,t.count(x)))
        t=t.replace(x,y)
    p.write_text(t)
    patch.extend(difflib.unified_diff(oldText.splitlines(True),t.splitlines(True),'d6h/'+name,'d6hf/'+name))
S=Path(__file__).resolve().parents[1]/'extra'
more('protocol.hpp',[('#include <d6h/history.h>','#include <d6hf/fallback.h>'),
                      ('Trace,Cell,Loads','Trace,Cell,Outcome,Event,Row,MatrixCell,Loads')])
more('client.cpp',[
 ('D6Status historyTrace(', (S/'client.inc').read_text()+'D6Status historyTrace('),
 ('    if(id==D6H_EXT_HISTORY){','''    if(id==D6HF_EXT_FALLBACK){
        const D6HFApiV2 table{version,size,sizeof(D6HFOutcome),sizeof(D6HFEvent),sizeof(D6HFRow),
                             readOutcome,readEvent,readRow,readCell};
        std::memcpy(out,&table,size);return D6_OK;
    }
    if(id==D6H_EXT_HISTORY){''')])
more('worker.cpp',[
 ('    bool entered=false;', '''    bool entered=false;
    historical::Engine* engine=nullptr;
    std::map<Id,std::unique_ptr<Joint>>* joints=nullptr;'''),
 ('        entered=true;', '''        if(!entered){
            engine->begin();
            if(engine->matrix && engine->observer.opt.capture)try{
                for(auto& j:*joints)engine->observer.journal.owners.emplace(&j.second->raw(),j.first);
            }catch(const std::bad_alloc&){engine->observer.journal.rowBudget=0;}
        }
        entered=true;
        auto& q=engine->observer.journal;
        ++q.substep;q.group=0;'''),
 ('        live=this;', '''        world.engine=&engine;world.joints=&joints;
        live=this;'''),
 ('            if(world.entered)invalidateViews();','''            if(world.entered){
                invalidateViews();
                s.position_phases=ctx.positionPhases-p;s.velocity_phases=ctx.velocityPhases-v;
                s.completed=ctx.completedFeedbackSubsteps-t;s.total=ctx.completedFeedbackSubsteps;
                engine.finish(s.position_phases,s.velocity_phases);
                D6Status failure=D6_INTERNAL;
                try{throw;}catch(D6Status rc){failure=rc;}
                catch(const std::invalid_argument&){failure=D6_INVALID;}
                catch(const std::exception&){failure=D6_SOURCE_REJECTED;}catch(...){}
                engine.observer.journal.complete(s,failure,false);
            }'''),
 ('        if(s.completed && s.position_phases){','''        // Preserve the original public error contract. On an actual fallback
        // the world has advanced. The companion outcome exposes those stats.
        if(!world.entered)engine.begin();
        auto last=engine.finish(s.position_phases,s.velocity_phases);
        engine.observer.journal.complete(s,last,true);
        if(last){invalidateViews();throw last;}
        if(s.completed && s.position_phases){'''),
 ('        case Trace:', '''        case Outcome:case Event:case Row:case MatrixCell:
            return engine.observer.journal.get(cmd,r);
        case Trace:''')])
(out/'history.patch').write_text(''.join(patch))
